/**
 * @file main.c
 * @brief ESP32-C3 SuperMini Plus Quad-8520 SoftAP Low-Latency WebSocket Flight Controller
 * @details 4x Coreless 8520 motors (75mm props) via AOD403 P-MOSFETs, MPU-6050 200Hz PID,
 *          GY-MP280 (BMP280) barometric altitude hold + 50cm auto-takeoff, non-blocking WS & 50ms telemetry.
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ctype.h>
#include <math.h>
#include <errno.h>
#include <limits.h>
#include <stdatomic.h>
#include <unistd.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "lwip/sockets.h"
#include "flight_ctrl.h"
#include "i2c_bus.h"
#include "web_ui_gz.h"

static const char *TAG = "QUAD_MAIN";

#define AP_WIFI_SSID            "ESP32-FC"
#define AP_WIFI_PASS            ""
#define AP_MAX_CONN             4
#define AP_WIFI_CHANNEL         6
#define AP_WIFI_TX_PWR_QDBM     78      /* 78 * 0.25 dBm = 19.5 dBm */
#define TELEMETRY_PERIOD_US     50000   /* 50 ms = 20 Hz telemetry push */
#define WS_MAX_RX_LEN           512
#define WS_MAX_TX_PAYLOAD       1536
#define WS_MAX_CONSEC_STALLS    4

#define OWNER_NONE              (-1)
#define OWNER_FAILSAFE_LOCK     (-2)

typedef struct {
    int fd;
    uint8_t stalls;
} ws_stall_entry_t;

static httpd_handle_t s_server = NULL;
static esp_timer_handle_t s_telem_timer = NULL;
static SemaphoreHandle_t s_ws_lock = NULL;
static atomic_bool s_telem_pending = ATOMIC_VAR_INIT(false);

static int s_owner_ws_fd = OWNER_NONE;
static ws_stall_entry_t s_ws_stalls[CONFIG_LWIP_MAX_SOCKETS];

static float sanitize_float(float v, float fallback)
{
    return isfinite(v) ? v : fallback;
}

static bool is_json_num_delim(char c)
{
    return (c == '\0' || c == ',' || c == '}' || isspace((unsigned char)c));
}

/* Lightweight zero-heap flat JSON field extractors for real-time 20-30Hz control packets */
static const char *find_json_key(const char *json, const char *key)
{
    if (!json || !key) return NULL;
    char pat[32];
    int n = snprintf(pat, sizeof(pat), "\"%s\"", key);
    if (n <= 0 || n >= (int)sizeof(pat)) return NULL;

    const char *p = json;
    while ((p = strstr(p, pat)) != NULL) {
        bool valid_key_pos = (p == json || p[-1] == '{' || p[-1] == ',' || isspace((unsigned char)p[-1]));
        const char *after = p + n;
        while (*after && isspace((unsigned char)*after)) after++;
        if (valid_key_pos && *after == ':') {
            after++;
            while (*after && isspace((unsigned char)*after)) after++;
            return after;
        }
        p = after;
    }
    return NULL;
}

static bool json_get_str(const char *json, const char *key, char *out, size_t out_sz)
{
    if (!out || out_sz == 0) return false;
    const char *val = find_json_key(json, key);
    if (!val || *val != '"') return false;
    val++;
    const char *end = strchr(val, '"');
    if (!end) return false;
    size_t len = (size_t)(end - val);
    if (len >= out_sz) len = out_sz - 1;
    memcpy(out, val, len);
    out[len] = '\0';
    return true;
}

static bool json_get_float(const char *json, const char *key, float *out)
{
    const char *val = find_json_key(json, key);
    if (!val || *val == '"') return false;
    errno = 0;
    char *end = NULL;
    float v = strtof(val, &end);
    if (errno == ERANGE || end == val || !isfinite(v) || !is_json_num_delim(*end)) {
        return false;
    }
    *out = v;
    return true;
}

static bool json_get_int(const char *json, const char *key, int *out)
{
    const char *val = find_json_key(json, key);
    if (!val || *val == '"') return false;
    errno = 0;
    char *end = NULL;
    long v = strtol(val, &end, 10);
    if (errno == ERANGE || end == val || v < INT_MIN || v > INT_MAX || !is_json_num_delim(*end)) {
        return false;
    }
    *out = (int)v;
    return true;
}

static bool json_get_u32(const char *json, const char *key, uint32_t *out)
{
    const char *val = find_json_key(json, key);
    if (!val || *val == '"' || *val == '-') return false;
    errno = 0;
    char *end = NULL;
    unsigned long v = strtoul(val, &end, 10);
    if (errno == ERANGE || end == val || !is_json_num_delim(*end)) {
        return false;
    }
    *out = (uint32_t)v;
    return true;
}

static void reset_stall_tracker(int fd)
{
    for (size_t i = 0; i < CONFIG_LWIP_MAX_SOCKETS; i++) {
        if (s_ws_stalls[i].fd == fd) {
            s_ws_stalls[i].fd = -1;
            s_ws_stalls[i].stalls = 0;
        }
    }
}

static uint8_t record_stall_and_check(int fd, bool reset)
{
    int free_idx = -1;
    for (size_t i = 0; i < CONFIG_LWIP_MAX_SOCKETS; i++) {
        if (s_ws_stalls[i].fd == fd) {
            if (reset) {
                s_ws_stalls[i].stalls = 0;
                return 0;
            }
            if (s_ws_stalls[i].stalls < 255) {
                s_ws_stalls[i].stalls++;
            }
            return s_ws_stalls[i].stalls;
        }
        if (s_ws_stalls[i].fd <= 0 && free_idx < 0) {
            free_idx = (int)i;
        }
    }
    if (!reset && free_idx >= 0) {
        s_ws_stalls[free_idx].fd = fd;
        s_ws_stalls[free_idx].stalls = 1;
        return 1;
    }
    return 0;
}

static void handle_owner_disconnect_locked(int sockfd)
{
    if (sockfd >= 0 && sockfd == s_owner_ws_fd) {
        flight_telemetry_t t;
        flight_ctrl_get_telemetry(&t);
        if (t.armed) {
            s_owner_ws_fd = OWNER_FAILSAFE_LOCK;
        } else {
            s_owner_ws_fd = OWNER_NONE;
        }
    }
}

/**
 * @brief Send one contiguous unmasked RFC-6455 text frame without blocking httpd.
 */
static bool ws_send_text_nonblock(httpd_handle_t hd, int fd, const char *payload, size_t len)
{
    if (!hd || fd < 0 || !payload || len > WS_MAX_TX_PAYLOAD) {
        return false;
    }

    uint8_t frame[4 + WS_MAX_TX_PAYLOAD];
    size_t hdr_len = 0;
    frame[0] = 0x81; /* FIN + TEXT opcode */
    if (len <= 125) {
        frame[1] = (uint8_t)len;
        hdr_len = 2;
    } else {
        frame[1] = 126;
        frame[2] = (uint8_t)((len >> 8) & 0xFF);
        frame[3] = (uint8_t)(len & 0xFF);
        hdr_len = 4;
    }
    memcpy(frame + hdr_len, payload, len);
    size_t total = hdr_len + len;

    int ret = httpd_socket_send(hd, fd, (const char *)frame, total, MSG_DONTWAIT);
    if (ret == (int)total) {
        record_stall_and_check(fd, true);
        return true;
    }

    bool should_close = false;
    if (ret == HTTPD_SOCK_ERR_TIMEOUT) {
        /* 0 bytes written; WS stream framing remains aligned unless client stays permanently stalled */
        if (record_stall_and_check(fd, false) >= WS_MAX_CONSEC_STALLS) {
            should_close = true;
        }
    } else {
        /* Partial write or fatal socket error: close immediately to avoid corrupting WS stream */
        should_close = true;
    }

    if (should_close) {
        bool was_owner = false;
        xSemaphoreTake(s_ws_lock, portMAX_DELAY);
        if (fd == s_owner_ws_fd) {
            was_owner = true;
            handle_owner_disconnect_locked(fd);
        }
        reset_stall_tracker(fd);
        xSemaphoreGive(s_ws_lock);

        if (was_owner) {
            flight_ctrl_trigger_link_failsafe();
        }
        httpd_sess_trigger_close(hd, fd);
    }
    return false;
}

static void send_hello_frame(httpd_handle_t hd, int fd)
{
    flight_telemetry_t t;
    flight_ctrl_get_telemetry(&t);

    char msg[512];
    int len = snprintf(
        msg, sizeof(msg),
        "{\"t\":\"hi\",\"id\":%d,"
        "\"pid\":{\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.2f,\"ky\":%.2f,\"mx\":%.0f},"
        "\"trim\":{\"r\":%.1f,\"p\":%.1f,\"y\":%.1f,\"ex\":%.2f,\"iy\":%d,\"im\":%d},"
        "\"alt\":{\"akp\":%.1f,\"aki\":%.1f,\"akd\":%.1f,\"hov\":%.0f,\"tk\":%.0f},"
        "\"mot\":{\"g\":[%d,%d,%d,%d],\"k\":[%.2f,%.2f,%.2f,%.2f]}}",
        fd,
        sanitize_float(t.pid.kp_rp, 0.85f),
        sanitize_float(t.pid.ki_rp, 0.10f),
        sanitize_float(t.pid.kd_rp, 0.18f),
        sanitize_float(t.pid.kp_yaw, 0.30f),
        sanitize_float(t.pid.max_throttle, FLIGHT_DEFAULT_MAX_PCT),
        sanitize_float(t.trim.roll_deg, 0.0f),
        sanitize_float(t.trim.pitch_deg, 0.0f),
        sanitize_float(t.trim.yaw_dps, 0.0f),
        sanitize_float(t.trim.expo, 0.30f),
        t.trim.imu_yaw_deg,
        t.trim.imu_mount,
        sanitize_float(t.alt_cfg.kp_alt, 18.0f),
        sanitize_float(t.alt_cfg.ki_alt, 6.0f),
        sanitize_float(t.alt_cfg.kd_alt, 12.0f),
        sanitize_float(t.alt_cfg.hover_thr_pct, 45.0f),
        sanitize_float(t.alt_cfg.takeoff_alt_m * 100.0f, 50.0f),
        t.motor_cfg.gpio[0], t.motor_cfg.gpio[1], t.motor_cfg.gpio[2], t.motor_cfg.gpio[3],
        sanitize_float(t.motor_cfg.multiplier[0], 1.00f),
        sanitize_float(t.motor_cfg.multiplier[1], 1.00f),
        sanitize_float(t.motor_cfg.multiplier[2], 1.00f),
        sanitize_float(t.motor_cfg.multiplier[3], 1.00f));

    if (len > 0 && len < (int)sizeof(msg)) {
        ws_send_text_nonblock(hd, fd, msg, (size_t)len);
    }
}

static void send_diag_frame(httpd_handle_t hd, int fd)
{
    flight_diag_t d;
    flight_ctrl_get_diag(&d);

    wifi_sta_list_t sta_list = {0};
    int sta_num = 0;
    int min_rssi = 0;
    if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK) {
        sta_num = sta_list.num;
        if (sta_list.num > 0) {
            min_rssi = sta_list.sta[0].rssi;
            for (int i = 1; i < sta_list.num; i++) {
                if (sta_list.sta[i].rssi < min_rssi) {
                    min_rssi = sta_list.sta[i].rssi;
                }
            }
        }
    }

    int8_t tx_qdbm = AP_WIFI_TX_PWR_QDBM;
    esp_wifi_get_max_tx_power(&tx_qdbm);

    char msg[1152];
    int len = snprintf(
        msg, sizeof(msg),
        "{\"t\":\"diag\",\"up\":%lld,\"heap\":%lu,\"nvs\":%s,\"mi\":%s,"
        "\"wifi\":{\"ssid\":\"%s\",\"ip\":\"192.168.4.1\",\"ch\":%d,\"tx\":%.1f,\"sta\":%d,\"rssi\":%d},"
        "\"imu\":{\"ok\":%s,\"cal\":%s,\"addr\":%u,\"who\":%u,\"err\":%lu,\"iy\":%d,\"im\":%d,\"az\":%.2f,\"tmp\":%.1f,"
        "\"bg\":[%.2f,%.2f,%.2f],\"sda\":%d,\"scl\":%d,\"sg\":%d,\"cg\":%d},"
        "\"baro\":{\"ok\":%s,\"addr\":%u,\"id\":%u,\"err\":%lu,\"prs\":%.2f,\"ref\":%.2f,\"alt\":%.2f,\"tmp\":%.1f},"
        "\"mot\":[{\"g\":%d,\"o\":%.1f,\"d\":%lu,\"p\":%d},"
        "{\"g\":%d,\"o\":%.1f,\"d\":%lu,\"p\":%d},"
        "{\"g\":%d,\"o\":%.1f,\"d\":%lu,\"p\":%d},"
        "{\"g\":%d,\"o\":%.1f,\"d\":%lu,\"p\":%d}]}",
        (long long)d.uptime_ms,
        (unsigned long)esp_get_free_heap_size(),
        d.nvs_saved ? "true" : "false",
        d.motor.initialized ? "true" : "false",
        AP_WIFI_SSID,
        AP_WIFI_CHANNEL,
        (float)tx_qdbm * 0.25f,
        sta_num,
        min_rssi,
        d.imu.healthy ? "true" : "false",
        d.imu.calibrated ? "true" : "false",
        (unsigned)d.imu.i2c_addr,
        (unsigned)d.imu.who_am_i,
        (unsigned long)d.imu.err_count,
        d.imu.yaw_align_deg,
        d.imu.mount_mode,
        sanitize_float(d.imu.az_g, 0.0f),
        sanitize_float(d.telem.imu_temp_c, 0.0f),
        sanitize_float(d.imu.bias_gx, 0.0f),
        sanitize_float(d.imu.bias_gy, 0.0f),
        sanitize_float(d.imu.bias_gz, 0.0f),
        d.imu.sda_level,
        d.imu.scl_level,
        I2C_BUS_SDA_GPIO,
        I2C_BUS_SCL_GPIO,
        d.baro.healthy ? "true" : "false",
        (unsigned)d.baro.i2c_addr,
        (unsigned)d.baro.chip_id,
        (unsigned long)d.baro.err_count,
        sanitize_float(d.baro.pressure_hpa, 0.0f),
        sanitize_float(d.baro.ref_hpa, 0.0f),
        sanitize_float(d.baro.altitude_m, 0.0f),
        sanitize_float(d.baro.temp_c, 0.0f),
        d.motor.gpio[0], sanitize_float(d.telem.motor_out[0], 0.0f), (unsigned long)d.motor.hw_duty[0], d.motor.pad_level[0],
        d.motor.gpio[1], sanitize_float(d.telem.motor_out[1], 0.0f), (unsigned long)d.motor.hw_duty[1], d.motor.pad_level[1],
        d.motor.gpio[2], sanitize_float(d.telem.motor_out[2], 0.0f), (unsigned long)d.motor.hw_duty[2], d.motor.pad_level[2],
        d.motor.gpio[3], sanitize_float(d.telem.motor_out[3], 0.0f), (unsigned long)d.motor.hw_duty[3], d.motor.pad_level[3]);

    if (len > 0 && len < (int)sizeof(msg)) {
        ws_send_text_nonblock(hd, fd, msg, (size_t)len);
    }
}

static esp_err_t ws_open_cb(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    int nodelay = 1;
    setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));
    return ESP_OK;
}

static void ws_close_cb(httpd_handle_t hd, int sockfd)
{
    (void)hd;
    bool was_owner = false;
    xSemaphoreTake(s_ws_lock, portMAX_DELAY);
    if (sockfd == s_owner_ws_fd) {
        was_owner = true;
        handle_owner_disconnect_locked(sockfd);
    }
    reset_stall_tracker(sockfd);
    xSemaphoreGive(s_ws_lock);

    if (was_owner) {
        ESP_LOGW(TAG, "Owner WebSocket (fd=%d) closed -> triggering link failsafe", sockfd);
        flight_ctrl_trigger_link_failsafe();
    }
    close(sockfd);
}

static int sample_ap_rssi_dbm(void)
{
    wifi_sta_list_t sta_list = {0};
    if (esp_wifi_ap_get_sta_list(&sta_list) != ESP_OK || sta_list.num <= 0) {
        return 0;
    }
    /* Report the weakest connected client RSSI so range alerts err on the safe side */
    int min_rssi = sta_list.sta[0].rssi;
    for (int i = 1; i < sta_list.num; i++) {
        if (sta_list.sta[i].rssi < min_rssi) {
            min_rssi = sta_list.sta[i].rssi;
        }
    }
    return min_rssi;
}

static void telemetry_work_cb(void *arg)
{
    httpd_handle_t hd = (httpd_handle_t)arg;
    if (!hd) {
        atomic_store(&s_telem_pending, false);
        return;
    }

    int client_fds[CONFIG_LWIP_MAX_SOCKETS];
    size_t fds_count = CONFIG_LWIP_MAX_SOCKETS;
    if (httpd_get_client_list(hd, &fds_count, client_fds) != ESP_OK || fds_count == 0) {
        atomic_store(&s_telem_pending, false);
        return;
    }

    int ws_fds[CONFIG_LWIP_MAX_SOCKETS];
    size_t ws_count = 0;
    for (size_t i = 0; i < fds_count; i++) {
        if (httpd_ws_get_fd_info(hd, client_fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET) {
            ws_fds[ws_count++] = client_fds[i];
        }
    }
    if (ws_count == 0) {
        atomic_store(&s_telem_pending, false);
        return;
    }

    flight_telemetry_t t;
    flight_ctrl_get_telemetry(&t);

    xSemaphoreTake(s_ws_lock, portMAX_DELAY);
    if (!t.armed && !t.dev_mode && !t.failsafe_landing && s_owner_ws_fd != OWNER_NONE) {
        s_owner_ws_fd = OWNER_NONE;
    } else if (t.failsafe_landing) {
        s_owner_ws_fd = OWNER_FAILSAFE_LOCK;
    }
    int owner_fd = s_owner_ws_fd;
    xSemaphoreGive(s_ws_lock);

    int rssi = sample_ap_rssi_dbm();
    bool is_hold = (t.alt_mode == FLIGHT_ALT_HOLD);
    bool is_tkof = (t.alt_mode == FLIGHT_ALT_TAKEOFF_SPINUP || t.alt_mode == FLIGHT_ALT_TAKEOFF_CLIMB);

    char json[576];
    int len = snprintf(
        json, sizeof(json),
        "{\"t\":\"tel\",\"armed\":%s,\"dev\":%s,\"fsl\":%s,\"fs\":%s,\"fsr\":\"%s\","
        "\"imu\":%s,\"cal\":%s,\"caling\":%s,\"baro\":%s,\"vbok\":%s,\"hold\":%s,\"tkof\":%s,\"am\":\"%s\","
        "\"cap\":%.0f,\"own\":%d,\"rssi\":%d,"
        "\"thrr\":%.1f,\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f,\"tmp\":%.1f,\"vbat\":%.2f,"
        "\"prs\":%.2f,\"btmp\":%.1f,\"alt\":%.2f,\"talt\":%.2f,\"vz\":%.2f,"
        "\"m\":[%.1f,%.1f,%.1f,%.1f]}",
        t.armed ? "true" : "false",
        t.dev_mode ? "true" : "false",
        t.failsafe_landing ? "true" : "false",
        t.failsafe_tripped ? "true" : "false",
        flight_ctrl_fs_reason_str(t.fs_reason),
        t.imu_ok ? "true" : "false",
        t.imu_calibrated ? "true" : "false",
        t.imu_calibrating ? "true" : "false",
        t.baro_ok ? "true" : "false",
        t.vbat_ok ? "true" : "false",
        is_hold ? "true" : "false",
        is_tkof ? "true" : "false",
        flight_ctrl_alt_mode_str(t.alt_mode),
        sanitize_float(t.pid.max_throttle, FLIGHT_DEFAULT_MAX_PCT),
        owner_fd,
        rssi,
        sanitize_float(t.throttle_ramped, 0.0f),
        sanitize_float(t.roll_deg, 0.0f),
        sanitize_float(t.pitch_deg, 0.0f),
        sanitize_float(t.yaw_rate_dps, 0.0f),
        sanitize_float(t.imu_temp_c, 0.0f),
        sanitize_float(t.vbat_v, 0.0f),
        sanitize_float(t.pressure_hpa, 0.0f),
        sanitize_float(t.baro_temp_c, 0.0f),
        sanitize_float(t.alt_m, 0.0f),
        sanitize_float(t.target_alt_m, 0.50f),
        sanitize_float(t.vz_mps, 0.0f),
        sanitize_float(t.motor_out[0], 0.0f),
        sanitize_float(t.motor_out[1], 0.0f),
        sanitize_float(t.motor_out[2], 0.0f),
        sanitize_float(t.motor_out[3], 0.0f));

    if (len > 0 && len < (int)sizeof(json)) {
        for (size_t i = 0; i < ws_count; i++) {
            ws_send_text_nonblock(hd, ws_fds[i], json, (size_t)len);
        }
    }

    /* Clear pending flag only after all sends complete so slow sockets cannot flood ctrl mbox */
    atomic_store(&s_telem_pending, false);
}

static void telemetry_timer_cb(void *arg)
{
    (void)arg;
    if (!s_server) return;
    if (atomic_exchange(&s_telem_pending, true)) {
        return;
    }
    if (httpd_queue_work(s_server, telemetry_work_cb, s_server) != ESP_OK) {
        atomic_store(&s_telem_pending, false);
    }
}

static bool client_has_control_lock(int fd)
{
    bool allowed = false;
    xSemaphoreTake(s_ws_lock, portMAX_DELAY);
    allowed = (s_owner_ws_fd == OWNER_NONE || s_owner_ws_fd == fd);
    xSemaphoreGive(s_ws_lock);
    return allowed;
}

static esp_err_t ws_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET) {
        /* Valid WS upgrades are completed internally by httpd_uri(); plain GET /ws is invalid */
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "WebSocket upgrade required");
        return ESP_FAIL;
    }

    httpd_ws_frame_t ws_pkt = {0};
    esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
    if (ret != ESP_OK) {
        return ret;
    }
    if (ws_pkt.len > WS_MAX_RX_LEN) {
        return ESP_ERR_INVALID_SIZE;
    }

    char buf[WS_MAX_RX_LEN + 1];
    if (ws_pkt.len > 0) {
        ws_pkt.payload = (uint8_t *)buf;
        ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        if (ret != ESP_OK) {
            return ret;
        }
        buf[ws_pkt.len] = '\0';
    } else {
        buf[0] = '\0';
    }

    if (ws_pkt.type != HTTPD_WS_TYPE_TEXT || ws_pkt.len == 0) {
        return ESP_OK;
    }

    int fd = httpd_req_to_sockfd(req);
    char type[16] = {0};
    if (!json_get_str(buf, "t", type, sizeof(type))) {
        return ESP_OK;
    }

    if (strcmp(type, "stop") == 0) {
        /* E-STOP is permitted from any connected client, even during failsafe landing */
        ESP_LOGW(TAG, "WS E-STOP from fd=%d", fd);
        flight_ctrl_emergency_stop();
        xSemaphoreTake(s_ws_lock, portMAX_DELAY);
        s_owner_ws_fd = OWNER_NONE;
        xSemaphoreGive(s_ws_lock);
        return ESP_OK;
    }

    if (strcmp(type, "hi") == 0) {
        send_hello_frame(req->handle, fd);
        return ESP_OK;
    }

    if (strcmp(type, "diag") == 0) {
        send_diag_frame(req->handle, fd);
        return ESP_OK;
    }

    if (strcmp(type, "p") == 0) {
        /* Immediate ping reply for accurate per-client RTT measurement */
        uint32_t ts = 0;
        if (json_get_u32(buf, "ts", &ts)) {
            char pong[48];
            int plen = snprintf(pong, sizeof(pong), "{\"t\":\"p\",\"ts\":%lu}", (unsigned long)ts);
            if (plen > 0 && plen < (int)sizeof(pong)) {
                ws_send_text_nonblock(req->handle, fd, pong, (size_t)plen);
            }
        }
        if (client_has_control_lock(fd)) {
            flight_ctrl_feed_watchdog();
        }
        return ESP_OK;
    }

    flight_telemetry_t cur;
    flight_ctrl_get_telemetry(&cur);
    if (cur.failsafe_landing) {
        /* Lock out all flight commands during soft auto-land (only E-STOP allowed) */
        return ESP_OK;
    }

    if (strcmp(type, "c") == 0) {
        if (!client_has_control_lock(fd)) return ESP_OK;

        float thr = 0.0f, roll = 0.0f, pitch = 0.0f, yaw = 0.0f;
        bool has_thr = json_get_float(buf, "thr", &thr);
        bool has_r   = json_get_float(buf, "roll", &roll);
        bool has_p   = json_get_float(buf, "pitch", &pitch);
        bool has_y   = json_get_float(buf, "yaw", &yaw);
        flight_ctrl_set_controls_masked(has_thr, thr, has_r, roll, has_p, pitch, has_y, yaw);
        return ESP_OK;
    }

    if (strcmp(type, "arm") == 0) {
        int v = 0;
        if (!json_get_int(buf, "v", &v)) return ESP_OK;
        if (!client_has_control_lock(fd)) {
            ESP_LOGW(TAG, "WS arm ignored: fd=%d lacks control lock", fd);
            return ESP_OK;
        }

        if (v != 0) {
            float arm_thr = 0.0f;
            if (json_get_float(buf, "thr", &arm_thr) && arm_thr > 5.0f) {
                ESP_LOGW(TAG, "WS arm rejected: client thr=%.1f%% > 5%%", arm_thr);
                return ESP_OK;
            }
            if (flight_ctrl_set_armed(true)) {
                xSemaphoreTake(s_ws_lock, portMAX_DELAY);
                s_owner_ws_fd = fd;
                xSemaphoreGive(s_ws_lock);
                ESP_LOGI(TAG, "ARMED via WS fd=%d", fd);
            }
        } else {
            if (flight_ctrl_set_armed(false)) {
                xSemaphoreTake(s_ws_lock, portMAX_DELAY);
                if (s_owner_ws_fd == fd) {
                    s_owner_ws_fd = OWNER_NONE;
                }
                xSemaphoreGive(s_ws_lock);
                ESP_LOGI(TAG, "DISARMED via WS fd=%d", fd);
            }
        }
        return ESP_OK;
    }

    if (strcmp(type, "dev") == 0) {
        int v = 0;
        if (!json_get_int(buf, "v", &v)) return ESP_OK;
        if (!client_has_control_lock(fd)) {
            ESP_LOGW(TAG, "WS dev ignored: fd=%d lacks control lock", fd);
            return ESP_OK;
        }
        if (v != 0) {
            if (flight_ctrl_set_dev_mode(true)) {
                xSemaphoreTake(s_ws_lock, portMAX_DELAY);
                s_owner_ws_fd = fd;
                xSemaphoreGive(s_ws_lock);
                ESP_LOGI(TAG, "DEV MODE ON via WS fd=%d", fd);
            }
        } else {
            if (flight_ctrl_set_dev_mode(false)) {
                xSemaphoreTake(s_ws_lock, portMAX_DELAY);
                if (s_owner_ws_fd == fd) {
                    s_owner_ws_fd = OWNER_NONE;
                }
                xSemaphoreGive(s_ws_lock);
                ESP_LOGI(TAG, "DEV MODE OFF via WS fd=%d", fd);
            }
        }
        return ESP_OK;
    }

    if (strcmp(type, "cal") == 0) {
        if (!cur.armed && !cur.dev_mode && client_has_control_lock(fd)) {
            flight_ctrl_calibrate_imu();
        }
        return ESP_OK;
    }

    if (strcmp(type, "hold") == 0) {
        int v = 0;
        if (!json_get_int(buf, "v", &v)) return ESP_OK;
        if (!client_has_control_lock(fd)) return ESP_OK;
        flight_ctrl_set_pos_hold(v != 0);
        return ESP_OK;
    }

    if (strcmp(type, "tkof") == 0) {
        if (!client_has_control_lock(fd)) return ESP_OK;
        if (flight_ctrl_start_auto_takeoff()) {
            xSemaphoreTake(s_ws_lock, portMAX_DELAY);
            s_owner_ws_fd = fd;
            xSemaphoreGive(s_ws_lock);
            ESP_LOGI(TAG, "AUTO TAKEOFF started via WS fd=%d", fd);
        }
        return ESP_OK;
    }

    if (strcmp(type, "land") == 0) {
        if (!client_has_control_lock(fd)) return ESP_OK;
        flight_ctrl_start_auto_land();
        return ESP_OK;
    }

    if (strcmp(type, "zalt") == 0) {
        if (!cur.armed && !cur.dev_mode && client_has_control_lock(fd)) {
            flight_ctrl_zero_baro();
        }
        return ESP_OK;
    }

    if (strcmp(type, "altcfg") == 0) {
        if (cur.armed || cur.dev_mode || !client_has_control_lock(fd)) return ESP_OK;

        flight_alt_cfg_t ac = cur.alt_cfg;
        json_get_float(buf, "akp", &ac.kp_alt);
        json_get_float(buf, "aki", &ac.ki_alt);
        json_get_float(buf, "akd", &ac.kd_alt);
        json_get_float(buf, "hov", &ac.hover_thr_pct);
        float tk_cm = ac.takeoff_alt_m * 100.0f;
        if (json_get_float(buf, "tk", &tk_cm)) {
            ac.takeoff_alt_m = tk_cm / 100.0f;
        }
        if (flight_ctrl_set_alt_cfg(&ac)) {
            send_hello_frame(req->handle, fd);
        }
        return ESP_OK;
    }

    if (strcmp(type, "pid") == 0) {
        if (cur.armed || cur.dev_mode || !client_has_control_lock(fd)) return ESP_OK;

        flight_pid_cfg_t cfg = cur.pid;
        json_get_float(buf, "kp", &cfg.kp_rp);
        json_get_float(buf, "ki", &cfg.ki_rp);
        json_get_float(buf, "kd", &cfg.kd_rp);
        json_get_float(buf, "ky", &cfg.kp_yaw);
        json_get_float(buf, "mx", &cfg.max_throttle);
        if (flight_ctrl_set_pid(&cfg)) {
            send_hello_frame(req->handle, fd);
        }
        return ESP_OK;
    }

    if (strcmp(type, "trim") == 0) {
        if (cur.armed || cur.dev_mode || !client_has_control_lock(fd)) return ESP_OK;

        flight_trim_cfg_t trim = cur.trim;
        json_get_float(buf, "r", &trim.roll_deg);
        json_get_float(buf, "p", &trim.pitch_deg);
        json_get_float(buf, "y", &trim.yaw_dps);
        json_get_float(buf, "ex", &trim.expo);
        int iy = trim.imu_yaw_deg;
        if (json_get_int(buf, "iy", &iy)) {
            trim.imu_yaw_deg = iy;
        }
        int im = trim.imu_mount;
        if (json_get_int(buf, "im", &im)) {
            trim.imu_mount = im;
        }
        if (flight_ctrl_set_trim(&trim)) {
            send_hello_frame(req->handle, fd);
        }
        return ESP_OK;
    }

    if (strcmp(type, "motcfg") == 0) {
        if (cur.armed || cur.dev_mode || !client_has_control_lock(fd)) return ESP_OK;

        flight_motor_cfg_t mc = cur.motor_cfg;
        json_get_int(buf, "g0", &mc.gpio[0]);
        json_get_int(buf, "g1", &mc.gpio[1]);
        json_get_int(buf, "g2", &mc.gpio[2]);
        json_get_int(buf, "g3", &mc.gpio[3]);
        json_get_float(buf, "k0", &mc.multiplier[0]);
        json_get_float(buf, "k1", &mc.multiplier[1]);
        json_get_float(buf, "k2", &mc.multiplier[2]);
        json_get_float(buf, "k3", &mc.multiplier[3]);
        if (flight_ctrl_set_motor_cfg(&mc)) {
            send_hello_frame(req->handle, fd);
        }
        return ESP_OK;
    }

    if (strcmp(type, "tm") == 0) {
        if (cur.armed || cur.dev_mode || !client_has_control_lock(fd)) return ESP_OK;
        int m_idx = -1;
        float spd = 0.0f;
        if (json_get_int(buf, "m", &m_idx) && json_get_float(buf, "s", &spd)) {
            flight_ctrl_set_motor_test(m_idx, spd);
        }
        return ESP_OK;
    }

    if (strcmp(type, "probe") == 0) {
        if (!cur.armed && !cur.dev_mode && client_has_control_lock(fd)) {
            flight_ctrl_request_imu_probe();
        }
        return ESP_OK;
    }

    if (strcmp(type, "pulse") == 0) {
        if (cur.armed || cur.dev_mode || !client_has_control_lock(fd)) return ESP_OK;
        int m_idx = -1;
        if (json_get_int(buf, "m", &m_idx)) {
            flight_ctrl_pulse_motor(m_idx);
        }
        return ESP_OK;
    }

    return ESP_OK;
}

static esp_err_t root_get_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Encoding", "gzip");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)HTML_INDEX_GZ, HTML_INDEX_GZ_LEN);
}

static esp_err_t stop_handler(httpd_req_t *req)
{
    flight_ctrl_emergency_stop();
    xSemaphoreTake(s_ws_lock, portMAX_DELAY);
    s_owner_ws_fd = OWNER_NONE;
    xSemaphoreGive(s_ws_lock);
    httpd_resp_set_type(req, "text/plain");
    return httpd_resp_send(req, "STOPPED", HTTPD_RESP_USE_STRLEN);
}

static httpd_handle_t start_webserver(void)
{
    s_ws_lock = xSemaphoreCreateMutex();
    if (!s_ws_lock) {
        ESP_LOGE(TAG, "Failed to create WS mutex");
        return NULL;
    }
    for (size_t i = 0; i < CONFIG_LWIP_MAX_SOCKETS; i++) {
        s_ws_stalls[i].fd = -1;
        s_ws_stalls[i].stalls = 0;
    }

    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    config.max_uri_handlers = 6;
    config.max_open_sockets = CONFIG_LWIP_MAX_SOCKETS - 3; /* Reserve lwIP internal sockets */
    config.lru_purge_enable = true;
    config.send_wait_timeout = 1;
    config.keep_alive_enable = true;
    config.keep_alive_idle = 2;
    config.keep_alive_interval = 1;
    config.keep_alive_count = 2;
    config.open_fn = ws_open_cb;
    config.close_fn = ws_close_cb;

    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP/WS server");
        return NULL;
    }

    const httpd_uri_t uris[] = {
        {.uri = "/",           .method = HTTP_GET, .handler = root_get_handler},
        {.uri = "/index.html", .method = HTTP_GET, .handler = root_get_handler},
        {.uri = "/stop",       .method = HTTP_GET, .handler = stop_handler},
        {.uri = "/ws",         .method = HTTP_GET, .handler = ws_handler, .is_websocket = true},
    };
    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(server, &uris[i]);
    }

    s_server = server;

    const esp_timer_create_args_t targs = {
        .callback = telemetry_timer_cb,
        .name = "ws_telem_20hz",
    };
    ESP_ERROR_CHECK(esp_timer_create(&targs, &s_telem_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_telem_timer, TELEMETRY_PERIOD_US));

    ESP_LOGI(TAG, "HTTP + WebSocket Server started (50ms telemetry, TCP_NODELAY, KeepAlive)");
    return server;
}

static void wifi_init_softap(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    wifi_config_t wifi_config = {
        .ap = {
            .ssid = AP_WIFI_SSID,
            .ssid_len = strlen(AP_WIFI_SSID),
            .channel = AP_WIFI_CHANNEL,
            .password = AP_WIFI_PASS,
            .max_connection = AP_MAX_CONN,
            .authmode = WIFI_AUTH_OPEN,
        },
    };

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_AP));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_AP, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    if (esp_wifi_set_max_tx_power(AP_WIFI_TX_PWR_QDBM) == ESP_OK) {
        ESP_LOGI(TAG, "Wi-Fi TX power set to 19.5dBm (low-latency PS_NONE)");
    }

    ESP_LOGI(TAG, "SoftAP active: SSID='%s' IP=192.168.4.1", AP_WIFI_SSID);
}

void app_main(void)
{
    ESP_LOGI(TAG, "================================================");
    ESP_LOGI(TAG, "ESP32-C3 SuperMini Plus Quad-8520 Controller");
    ESP_LOGI(TAG, "GY-MP280 Alt-Hold + 50cm Auto-Takeoff + WS 20Hz");
    ESP_LOGI(TAG, "================================================");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(flight_ctrl_init());
    wifi_init_softap();
    start_webserver();

    ESP_LOGI(TAG, "Ready. Connect to '%s' -> http://192.168.4.1", AP_WIFI_SSID);
}
