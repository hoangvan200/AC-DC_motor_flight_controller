# ESP32-C3 SuperMini Plus — Bộ Điều Khiển Drone Quad-8520

Hệ thống điều khiển bay quadcopter mini sử dụng **ESP32-C3 SuperMini Plus** chạy trên nền **PlatformIO + ESP-IDF 6.1.0**, tích hợp ổn định góc nghiêng **PID 200Hz**, giữ độ cao bằng áp suất kế **GY-MP280 (50Hz)** + cất cánh tự động, đo điện áp pin **1Hz** trên `GPIO 0`, điều khiển độ trễ thấp qua **WebSocket (`/ws`)** và truyền telemetry mỗi **50ms (20Hz)** trực tiếp lên trình duyệt điện thoại.

---

## 1. Cấu Hình Phần Cứng & Sơ Đồ Kết Nối

| Thành phần | Thông số / Chân kết nối | Ghi chú |
| :--- | :--- | :--- |
| **Vi điều khiển** | ESP32-C3 SuperMini Plus (`4MB Flash`, RISC-V 160MHz) | SoftAP **`ESP32-FC`** (`19.5 dBm`), tắt tiết kiệm pin Wi-Fi (`WIFI_PS_NONE`), nạp/log qua USB Serial/JTAG |
| **Cảm biến IMU** | MPU-6050 (GY-521), I2C `400kHz`, địa chỉ `0x68` | `SDA = GPIO 7`, `SCL = GPIO 6`, `AD0 = GND`; đặt phẳng: `+Y` hướng mũi, `+X` sang phải, `+Z` lên trên |
| **Áp suất kế (Baro)** | GY-MP280 (BMP280 / BME280), dùng chung I2C `400kHz` | `SDA = GPIO 7`, `SCL = GPIO 6`, địa chỉ `0x76` hoặc `0x77` |
| **Động cơ & Cánh** | 4× Coreless 8520 + cánh quạt 75mm (Props-In) | Mặc định: `M1` Trước-Trái (**CW**, `GPIO 3`) · `M2` Trước-Phải (**CCW**, `GPIO 4`) · `M3` Sau-Phải (**CW**, `GPIO 5`) · `M4` Sau-Trái (**CCW**, `GPIO 10`). Có thể đổi chân GPIO và hệ số bù tốc độ trong **`SETTINGS`** |
| **Mạch công suất** | 4× P-MOSFET **AOD403** (`[G-D-S]`) + 4× trở kéo **10kΩ** + 4× diode **1N5819** | PWM `15kHz` đảo pha (LOW = mở, HIGH = khóa); vạch bạc Cathode `1N5819` nối vào `[D]` / Motor `(+)` |
| **Đo điện áp pin (VBAT)** | Cầu chia áp **`47kΩ / 47kΩ`** từ `LiPo (+)` đến `GND` → **`GPIO 0`** (`ADC1_CH0`) | Tỉ lệ chia `1:2` (`4.20V` pin đầy → `2.10V` tại `GPIO 0`), bù sai số `+0.025V` (`BATTERY_OFFSET_VOLTS`); đọc `1Hz` trên task riêng, không ảnh hưởng xung PWM MOSFET |
| **Nguồn & Pin** | Pin **R-Line 1S 3.7V 500mAh 95C** (`4.20V` đầy) qua jack **XT30** + **MT3608** + 2× tụ **220µF/10V** | Bus `VBAT` cấp thẳng `[S]` MOSFET bằng dây `18–20 AWG`; `MT3608` tăng áp lên đúng **`5.00V`** cấp chân `5V` ESP32-C3 |

Xem chi tiết sơ đồ nguyên lý và đấu dây tại [SCHEMATIC.md](SCHEMATIC.md), [BREADBOARD_WIRING.md](BREADBOARD_WIRING.md) và file KiCad [pcb/project_d.kicad_sch](pcb/project_d.kicad_sch).

### Lưu ý an toàn bắt buộc trước khi cấp nguồn
1. **Chỉnh `MT3608` về đúng `5.00V` trước khi nối vào ESP32-C3 `5V`** (biến trở mặc định từ nhà sản xuất có thể vượt quá 15V gây cháy mạch).
2. **Không dẫn dòng motor qua breadboard hay dây Dupont mảnh:** Bus nguồn `XT30 (+) -> C1 -> 4 chân [S]` và `4 dây Motor (-) -> C1 -> XT30 (-)` phải hàn bằng dây lớn (`18–20 AWG`), nếu không sụt áp sẽ làm chỉ 1 motor quay hoặc tắt ngang khi kéo ga.
3. **Đúng cực tính `1N5819` và `XT30`:** Vạch bạc/xám của `1N5819` nối vào chân giữa `[D]` / `(+)` motor; cạnh phẳng trên jack `XT30` là `(+)`, cạnh vát chữ D là `(-)`.
4. **Tháo toàn bộ cánh quạt 75mm** trong mọi bước kiểm tra motor, hiệu chỉnh IMU hoặc test trên bàn.

---

## 2. Hướng Dẫn Kết Nối & Điều Khiển Trên Điện Thoại

### Bước 1: Kết nối Wi-Fi & mở giao diện điều khiển
1. Cấp nguồn pin LiPo vào jack `XT30` (để drone đứng yên phẳng ~1 giây để MPU-6050 tự hiệu chỉnh gyro khi khởi động).
2. Trên điện thoại, kết nối vào mạng Wi-Fi **`ESP32-FC`** (Wi-Fi mở, không mật khẩu). *(Nếu điện thoại hiện thông báo "Không có Internet", chọn giữ kết nối Wi-Fi này).*
3. Mở trình duyệt (Chrome / Safari) và truy cập: **`http://192.168.4.1`**
4. **Xoay ngang điện thoại (Landscape)** và có thể bấm nút **`FULL: OFF`** ở góc trên phải để bật chế độ toàn màn hình (**`FULL: ON`**).

### Bước 2: Làm quen bố cục giao diện 3 cột
- **Cột Trái — Joystick Điều Hướng (`DIRECTION ROLL / PITCH`):**
  - Vuốt cảm ứng đa điểm để nghiêng drone trái/phải (`Roll ±20°`) và tiến/lùi (`Pitch ±20°`).
  - Thả tay tự động trả về tâm `(0°, 0°)`, có đường cong `Expo` làm mịn vùng gần tâm.
- **Cột Giữa — Thông Số Bay, Kiểm Tra Phần Cứng & Cảnh Báo (cập nhật mỗi `50ms`):**
  - **Các huy hiệu trạng thái:** `DISARMED / ARMED / AUTO-LAND / DEV MODE`, `IMU: OK / UNCAL / ERR`, `MP280: OK / ERR`, `MODE: MANUAL / HOLD / TAKEOFF / LAND`, `LOCK: YOU / FREE / VIEW ONLY`, `CAP: 70%`.
  - **Thanh chất lượng sóng:** hiển thị cường độ sóng **`RSSI (dBm)`**, độ trễ **`RTT (ms)`** và nhiệt độ IMU **`TEMP (°C)`**.
  - **2 Tab chuyển đổi (`FLIGHT HUD` / `CONNECT CHECKER`):**
    - **`FLIGHT HUD`** *(hỗ trợ cuộn dọc khi nội dung vượt khung nhìn)*: hiển thị góc `ROLL`, `PITCH`, tốc độ xoay `YAW/s`, ga hiện tại `THR OUT`, điện áp pin realtime **`VBAT (V)`**, thẻ **`GY-MP280 BAROMETER & ALT HOLD`** (`ALT`, `PRESSURE`, `MP280 TEMP`, `VERT SPD`, nút `ZERO ALT`), đường chân trời cân bằng và 4 thanh công suất `M1 FL`, `M2 FR`, `M4 RL`, `M3 RR`.
    - **`CONNECT CHECKER`**: kiểm tra chi tiết I2C MPU-6050 (`WHO_AM_I`, `Mount / AZ`, gyro bias, số lỗi), GY-MP280, trạng thái GPIO thực tế, nút `PROBE I2C`, `ZERO ALT`, `PULSE 12%` từng motor, thông tin Wi-Fi/NVS/Heap.
- **Cột Phải — Ga & Nút Chức Năng:**
  - **`BASE` (cột xanh dương, Sticky):** Thanh ga nền `0–100%`, **giữ nguyên mức** khi bạn thả tay (tự về `0%` khi Disarm / E-STOP / Failsafe).
  - **`BOOST` (cột xanh lá, Auto-Return):** Thanh ga cất cánh / tăng tốc `+0%` đến `+100%`. Tổng ga ra 4 motor là $\min(100\%, \text{BASE} + \text{BOOST})$. Kéo lên để cả 4 motor cùng tăng tốc/cất cánh đều; khi thả tay tự bật về `+0%` để drone giữ lại ở mức ga nền `BASE`.
  - **`YAW RATE`:** Thanh trượt ngang xoay mũi trái/phải (`±90°/s`), tự về `0` khi thả tay.
  - **Thanh công cụ góc trên:**
    - **`FULL: OFF / ON`:** Bật/tắt chế độ hiển thị toàn màn hình (Fullscreen API).
    - **`BEEP: ON / OFF`:** Bật/tắt âm thanh cảnh báo sóng yếu trên điện thoại.
    - **`SETTINGS`:** Mở bảng cấu hình PID, Trim, Expo, hướng cảm biến (`IMU Yaw°`, `IMU Mount`), Alt-Hold và Motor Test.
  - **Các nút lệnh:**
    - **`ARM` / `DISARM`:** Mở khóa hoặc khóa động cơ khi bay.
    - **`DEV: OFF / ON`:** Chế độ kiểm tra hướng nghiêng tự động (chỉ bật khi đang `DISARMED` và IMU đã hiệu chỉnh). Khi bật **`DEV: ON`**, drone nằm phẳng thì 4 motor đứng yên (`0%`); vùng chết **`1.8°`** trên trục tay đòn (tương đương ~**`2.5°`** nếu chỉ nghiêng 1 trục Roll/Pitch), có bù sớm theo tốc độ gyro (`phase-lead`) và tách riêng 1 motor khi nghiêng chéo vào góc (`±33°`), trong khi nghiêng thẳng trái/phải/trước/sau vẫn quay đều 2 motor cùng bên (giới hạn an toàn tối đa `40%`, nghiêng quá `65°` hoặc mất kết nối `800ms` tự ngắt).
    - **`POS HOLD` / `TAKEOFF 50cm` / `AUTO LAND`:** Bật/tắt giữ độ cao bằng GY-MP280, tự động cất cánh lên độ cao mục tiêu (mặc định `50cm`) hoặc tự động hạ cánh (yêu cầu cảm biến GY-MP280 hoạt động).
    - **`CALIB IMU`:** Hiệu chỉnh lại điểm 0 của gyro (chỉ dùng khi đang `DISARMED`, không bật `DEV`, và đặt drone trên mặt phẳng đứng yên).
    - **`ZERO` / `ZERO ALT`:** `ZERO` đưa ngay `BASE`, `BOOST`, Joystick, `YAW` và các thanh test motor về `0`; `ZERO ALT` đặt lại mốc độ cao `0.00m` cho áp suất kế.
    - **`EMERGENCY STOP`:** Nút đỏ khẩn cấp — cắt toàn bộ 4 motor ngay lập tức (hoạt động từ mọi thiết bị đang kết nối).

### Bước 3: Quy trình bay thử an toàn
1. Đặt drone trên mặt phẳng ngang, kiểm tra trên web thấy **`WS: LIVE`** và **`IMU: OK`**. Nếu vừa di chuyển drone lúc bật nguồn, bấm **`CALIB IMU`** và chờ ~1 giây.
2. Đảm bảo **`BASE` = `0%`**, bấm nút **`ARM`** (huy hiệu chuyển sang **`ARMED`**, nút đổi sang **`DISARM`**).
   > *Lưu ý: Nếu kéo `BASE` hoặc `BOOST` khi chưa `ARM`, động cơ sẽ không quay và màn hình sẽ nhắc nháy viền vàng ở nút `ARM`.*
3. Kéo nhẹ **`BOOST`** hoặc **`BASE`** lên `> 6%` để cả 4 động cơ cùng chạy và kiểm tra phản ứng cân bằng khi nghiêng tay nhẹ (nếu test không cánh) hoặc cho cất cánh thấp `20–30 cm` ở nơi thoáng.

---

## 3. Giải Thích Các Thông Số Trong `SETTINGS`

Tất cả thông số nhóm 1, 2, 3 & 4 chỉ lưu được khi drone đang **`DISARMED`** và tắt **`DEV MODE`**. Sau khi chỉnh xong, bấm **`SAVE TO NVS`** để lưu vĩnh viễn vào bộ nhớ flash (NVS **`cfg_v5`**, không bị mất khi rút pin; vẫn tương thích ngược với cấu hình `v4`).

### Nhóm 1: PID & Giới Hạn An Toàn

| Thông số | Mặc định | Giới hạn | Tác dụng & Hướng dẫn chỉnh |
| :--- | :---: | :---: | :--- |
| **`Kp R/P`** | **`0.85`** | `0.0 – 5.0` | Độ nhạy cân bằng Roll/Pitch. Drone yếu/lắc chậm thì tăng nhẹ (`+0.05`); rung lắc nhanh thì giảm xuống. |
| **`Ki R/P`** | **`0.10`** | `0.0 – 2.0` | Lực bù sai số tích lũy lâu dài (giúp giữ thăng bằng khi lệch tâm nhẹ hoặc gió nhẹ). |
| **`Kd R/P`** | **`0.18`** | `0.0 – 2.0` | Độ hãm/giảm chấn theo tốc độ góc gyro, dập dao động và chống vọt lố. |
| **`Kp Yaw`** | **`0.30`** | `0.0 – 3.0` | Độ giữ hướng xoay Yaw, chống drone tự xoay vòng quanh trục đứng. |
| **`Max Thr %`** | **`70`** | `20 – 100` | Trần ga tập thể tối đa (%) — giới hạn công suất đỉnh để dễ kiểm soát khi mới bay thử. |

### Nhóm 2: Trim, Độ Mượt Tay Cầm (`Expo`) & Hướng Cảm Biến

| Thông số | Mặc định | Giới hạn | Tác dụng & Hướng dẫn chỉnh |
| :--- | :---: | :---: | :--- |
| **`Roll Trim°`** | **`0.0`** | `-10.0°` .. `+10.0°` | Bù trôi **trái / phải** khi drone bị lệch trọng tâm nhẹ. |
| **`Pitch Trim°`** | **`0.0`** | `-10.0°` .. `+10.0°` | Bù trôi **tiến / lùi**. |
| **`Yaw Trim`** | **`0.0`** | `-30.0` .. `+30.0` (`°/s`) | Bù lực xoắn làm mũi drone tự xoay nhẹ khi thả thanh Yaw. |
| **`Expo (0-0.7)`** | **`0.30`** | `0.0 – 0.7` | Làm mịn phản hồi quanh tâm Joystick & Yaw (`0.0` = tuyến tính; `0.30` = êm ở vùng tâm, nhạy dần ra biên). |
| **`IMU Yaw°`** | **`180°`** | `180° / -180° / 90° / 0° / 270°` | Góc xoay ngang của mạch MPU-6050 so với mũi drone. |
| **`IMU Mount`** | **`Normal`** | `Normal / Invert Pitch / Invert Roll / Upside-Down` | Tùy chỉnh chiều gắn hoặc đảo riêng trục Pitch/Roll cho MPU-6050 khi lắp đặt trên khung. |

### Nhóm 3: Giữ Độ Cao (`GY-MP280 Alt-Hold`) & Tự Động Cất Cánh

| Thông số | Mặc định | Giới hạn | Tác dụng & Hướng dẫn chỉnh |
| :--- | :---: | :---: | :--- |
| **`Alt Kp (%/m)`** | **`18.0`** | `0.0 – 80.0` | Độ phản hồi ga theo sai lệch độ cao so với mốc giữ. |
| **`Alt Ki (%/ms)`** | **`6.0`** | `0.0 – 40.0` | Bù tích lũy theo thời gian khi pin sụt áp để giữ ổn định độ cao. |
| **`Alt Kd (%/m/s)`** | **`12.0`** | `0.0 – 50.0` | Giảm chấn theo vận tốc lên/xuống `vz`, hạn chế nhấp nhô độ cao. |
| **`Hover Thr %`** | **`45`** | `20 – 80` | Mức ga ước lượng để drone đứng lơ lửng khi chuyển sang `POS HOLD` / `TAKEOFF`. |
| **`Takeoff (cm)`** | **`50`** | `20 – 300` | Độ cao mục tiêu khi bấm `TAKEOFF 50cm` (mặc định `50 cm`). |

### Nhóm 4: Cấu Hình Chân GPIO & Hệ Số Tốc Độ Động Cơ (`GPIO SETUP` & `MOTOR MULTIPLIER`)
- **Đổi chân PWM động cơ (`GPIO 1, 3, 4, 5, 10, 20, 21`):** Cho phép chọn lại chân GPIO cho `M1 FL`, `M2 FR`, `M3 RR`, `M4 RL` trực tiếp trên giao diện web (bắt buộc **4 chân khác nhau**). Firmware tự loại trừ các chân bận/nguy hiểm: Flash (`12–17`), USB Serial/JTAG (`18–19`), I2C (`6–7`), ADC đo pin (`0`) và strapping pins (`2, 8, 9`).
- **Hệ số bù tốc độ từng động cơ (`M1–M4 Mult (x)`):** Phạm vi **`0.50 – 1.50`** (mặc định **`1.00`**), dùng để cân chỉnh chênh lệch lực đẩy giữa 4 motor coreless. Đầu ra sau khi nhân hệ số vẫn bị khóa theo trần an toàn của chế độ hiện tại (`100%` khi `ARMED`, `40%` khi `DEV MODE` / Motor Test).
- Khi thay đổi GPIO thành công, firmware tự dừng toàn bộ motor, cấu hình lại kênh LEDC (`ledc_set_duty` + `ledc_update_duty`, bỏ `ledc_fade_func_install`), và cập nhật lại nhãn GPIO trên các thanh test motor.

### Nhóm 5: Kiểm Tra Từng Động Cơ (`Individual Motor Test`)
- Gồm 4 thanh trượt **`M1 FL`**, **`M2 FR`**, **`M4 RL`**, **`M3 RR`** (`0 – 40%`), hiển thị động chân GPIO đang cấu hình, chỉ hoạt động khi **`DISARMED`** và không đang `CALIB IMU`.
- Dùng để kiểm tra từng motor, chiều quay CW/CCW và độ rung trước khi bay. Đóng cửa sổ `SETTINGS` (`CLOSE`), bấm `ZERO` hoặc bấm `ARM` sẽ tự động đưa cả 4 thanh test về `0%`.

---

## 4. Cảnh Báo Sóng Yếu & Cơ Chế An Toàn (Failsafe)

- **Cảnh báo khoảng cách qua `RSSI` & `RTT`:**
  - **Mức Vàng (`RSSI <= -72 dBm` hoặc `RTT > 250 ms`):** Banner vàng cảnh báo `WARNING: WEAK LINK` + tiếng bíp nhẹ + rung ngắn.
  - **Mức Đỏ nguy hiểm (`RSSI <= -82 dBm`):** Banner đỏ nhấp nháy `CRITICAL: SIGNAL TOO WEAK - RETURN NOW!` + bíp dồn + rung cảnh báo.
  - **Mất gói (`> 400 ms` không nhận telemetry):** Cảnh báo đỏ `LINK STALL` và tự động kết nối lại WebSocket.
- **Tự động hạ cánh mềm (`Soft Auto-Land`):** Nếu mất tín hiệu điều khiển quá **`800 ms`** (hoặc mất socket thiết bị đang giữ quyền điều khiển khi đang bay), drone tự giữ thăng bằng `Roll = 0, Pitch = 0, Yaw = 0`, giảm ga êm (`18%/giây`) xuống dưới ngưỡng chạy không tải rồi tự `DISARM`. Trong lúc đang hạ cánh mềm, mọi lệnh điều khiển đều bị khóa (trừ **`EMERGENCY STOP`**).
- **Ngắt khẩn cấp tức thì:** Bấm **`EMERGENCY STOP`**, nghiêng quá **`55°`** (`Roll` hoặc `Pitch`), hoặc lỗi giao tiếp `IMU` sẽ cắt ngay lập tức toàn bộ 4 động cơ.
- **Khóa 1 người điều khiển:** Khi đang `ARMED`, chỉ thiết bị đã bấm `ARM` mới có quyền gửi lệnh lái (`LOCK: YOU`); các máy khác chỉ xem được thông số (`VIEW ONLY`) nhưng vẫn bấm được `EMERGENCY STOP` để đảm bảo an toàn.

---

## 5. Biên Dịch, Tối Ưu Dung Lượng & Nạp Firmware (PlatformIO)

### Cập nhật giao diện Web (Gzip)
Giao diện nguồn nằm ở [src/web_ui.h](src/web_ui.h), được nén gzip sẵn vào [src/web_ui_gz.h](src/web_ui_gz.h) (`46,504 B → 13,208 B`, còn **`28.4%`**) và phục vụ trực tiếp với header `Content-Encoding: gzip`. Mỗi khi sửa `src/web_ui.h`, cần chạy lại script tạo `web_ui_gz.h` trước khi biên dịch:

```bash
python tools/gen_web_gz.py
```

### Tối ưu Flash & RAM trên ESP32-C3 (`4MB Flash`)
- **`sdkconfig.defaults`:** Biên dịch theo dung lượng **`-Os`**, tắt assertion & `ESP_ERR_TO_NAME_LOOKUP`, nâng mức log mặc định lên `WARN`, lược bỏ các thành phần không dùng cho Open SoftAP (`WPA3/OWE/Enterprise`, các cipher/bundle/error strings nặng của mbedTLS, `IPv6/ND6/mDNS`). Vẫn giữ `ESP_WIFI_MBEDTLS_CRYPTO=y` và `LWIP_NETIF_LOOPBACK=y` theo yêu cầu của ESP-IDF 6.1.
- **Tính độ cao áp suất kế ([src/bmp280.c](src/bmp280.c)):** Thay `powf()` bằng khai triển Taylor bậc 2 (sai số `<0.1 mm` ở `50 m`, `<3 cm` ở `500 m`) để tránh link hàm `powf()` vào firmware.
- **Điều khiển PWM ([src/motor_driver.c](src/motor_driver.c)):** Chuyển từ `ledc_set_duty_and_update` sang `ledc_set_duty` + `ledc_update_duty`, bỏ `ledc_fade_func_install`.

### Biên dịch & Nạp

```bash
# Biên dịch firmware cho ESP32-C3 (esp32-c3-devkitm-1)
pio run

# Nạp firmware qua cổng USB Serial/JTAG (thay COM11 bằng cổng thực tế)
pio run -t upload --upload-port COM11

# Mở Serial Monitor 115200 baud để xem log khởi động & trạng thái ARM/Failsafe
pio device monitor -b 115200 -p COM11
```
