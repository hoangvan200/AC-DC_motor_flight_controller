# ESP32-WROOM-32 DevKit V1 — Bộ Điều Khiển Drone Quad-8520

Hệ thống điều khiển bay quadcopter mini sử dụng **DOIT ESP32 DEVKIT V1 (ESP32-WROOM-32)** chạy trên nền **PlatformIO + ESP-IDF 6.1.0**, tích hợp ổn định góc nghiêng **PID 200Hz**, điều khiển độ trễ thấp qua **WebSocket (`/ws`)** và truyền telemetry mỗi **50ms (20Hz)** trực tiếp lên trình duyệt điện thoại.

---

## 1. Cấu Hình Phần Cứng & Sơ Đồ Kết Nối

| Thành phần | Thông số / Chân kết nối | Ghi chú |
| :--- | :--- | :--- |
| **Vi điều khiển** | DOIT ESP32 DEVKIT V1 (`ESP32-WROOM-32`, 4MB Flash) | SoftAP `19.5 dBm`, tắt tiết kiệm pin Wi-Fi (`WIFI_PS_NONE`) |
| **Cảm biến IMU** | MPU-6050 (GY-521), I2C `400kHz`, địa chỉ `0x68` | `SDA = GPIO 21`, `SCL = GPIO 22`, `AD0 = GND`; đặt phẳng: `+Y` hướng mũi, `+X` sang phải, `+Z` lên trên |
| **Động cơ & Cánh** | 4× Coreless 8520 + cánh quạt 75mm | `M1` Trước-Trái (**CW**, `GPIO 4`) · `M2` Trước-Phải (**CCW**, `GPIO 16`) · `M3` Sau-Phải (**CW**, `GPIO 17`) · `M4` Sau-Trái (**CCW**, `GPIO 18`) |
| **Mạch công suất** | 4× P-MOSFET **AOD403** (`[G-D-S]`) + 4× trở kéo **10kΩ** + 4× diode **1N5819** | PWM `15kHz` đảo pha (LOW = mở, HIGH = khóa); vạch bạc Cathode `1N5819` nối vào `[D]` / Motor `(+)` |
| **Nguồn & Pin** | Pin **R-Line 1S 3.7V 500mAh 95C** qua jack **XT30** + **MT3608** + 2× tụ **220µF/10V** | Bus `VBAT` cấp thẳng `[S]` MOSFET bằng dây `18–20 AWG`; `MT3608` tăng áp lên đúng **`5.00V`** cấp chân `VIN` ESP32 |

Xem chi tiết sơ đồ nguyên lý và đấu dây tại [SCHEMATIC.md](SCHEMATIC.md), [BREADBOARD_WIRING.md](BREADBOARD_WIRING.md) và file KiCad [pcb/project_d.kicad_sch](pcb/project_d.kicad_sch).

### Lưu ý an toàn bắt buộc trước khi cấp nguồn
1. **Chỉnh `MT3608` về đúng `5.00V` trước khi nối vào ESP32 `VIN`** (biến trở mặc định từ nhà sản xuất có thể vượt quá 15V gây cháy mạch).
2. **Không dẫn dòng motor qua breadboard hay dây Dupont mảnh:** Bus nguồn `XT30 (+) -> C1 -> 4 chân [S]` và `4 dây Motor (-) -> C1 -> XT30 (-)` phải hàn bằng dây lớn (`18–20 AWG`), nếu không sụt áp sẽ làm chỉ 1 motor quay hoặc tắt ngang khi kéo ga.
3. **Đúng cực tính `1N5819` và `XT30`:** Vạch bạc/xám của `1N5819` nối vào chân giữa `[D]` / `(+)` motor; cạnh phẳng trên jack `XT30` là `(+)`, cạnh vát chữ D là `(-)`.
4. **Tháo toàn bộ cánh quạt 75mm** trong mọi bước kiểm tra motor, hiệu chỉnh IMU hoặc test trên bàn.

---

## 2. Hướng Dẫn Kết Nối & Điều Khiển Trên Điện Thoại

### Bước 1: Kết nối Wi-Fi & mở giao diện điều khiển
1. Cấp nguồn pin LiPo vào jack `XT30` (để drone đứng yên phẳng ~1 giây để MPU-6050 tự hiệu chỉnh gyro khi khởi động).
2. Trên điện thoại, kết nối vào mạng Wi-Fi **`ESP32-Quad-Control`** (Wi-Fi mở, không mật khẩu). *(Nếu điện thoại hiện thông báo "Không có Internet", chọn giữ kết nối Wi-Fi này).*
3. Mở trình duyệt (Chrome / Safari) và truy cập: **`http://192.168.4.1`**
4. **Xoay ngang điện thoại (Landscape)** để sử dụng giao diện điều khiển 3 cột tối ưu.

### Bước 2: Làm quen bố cục giao diện 3 cột
- **Cột Trái — Joystick Điều Hướng (`DIRECTION ROLL / PITCH`):**
  - Vuốt cảm ứng đa điểm để nghiêng drone trái/phải (`Roll ±20°`) và tiến/lùi (`Pitch ±20°`).
  - Thả tay tự động trả về tâm `(0°, 0°)`, có đường cong `Expo` làm mịn vùng gần tâm.
- **Cột Giữa — Thông Số Bay & Cảnh Báo (cập nhật mỗi `50ms`):**
  - **Các huy hiệu trạng thái:** `DISARMED / ARMED / AUTO-LAND`, `IMU: OK / UNCAL / ERR`, `LOCK: YOU / FREE / VIEW ONLY`, `CAP: 70%`.
  - **Thanh chất lượng sóng:** hiển thị cường độ sóng **`RSSI (dBm)`**, độ trễ **`RTT (ms)`** và nhiệt độ **`TEMP (°C)`**.
  - **Thông số góc & công suất:** góc `ROLL`, `PITCH`, tốc độ xoay `YAW/s`, ga hiện tại `THR OUT`, đường chân trời cân bằng và 4 thanh công suất `M1 FL`, `M2 FR`, `M4 RL`, `M3 RR`.
- **Cột Phải — Ga & Nút Chức Năng:**
  - **`BASE` (cột xanh dương, Sticky):** Thanh ga nền `0–100%`, **giữ nguyên mức** khi bạn thả tay (tự về `0%` khi Disarm / E-STOP / Failsafe).
  - **`BOOST` (cột xanh lá, Auto-Return):** Thanh ga cất cánh / tăng tốc `+0%` đến `+100%`. Tổng ga ra 4 motor là $\min(100\%, \text{BASE} + \text{BOOST})$. Kéo lên để cả 4 motor cùng tăng tốc/cất cánh đều; khi thả tay tự bật về `+0%` để drone giữ lại ở mức ga nền `BASE`.
  - **`YAW RATE`:** Thanh trượt ngang xoay mũi trái/phải (`±90°/s`), tự về `0` khi thả tay.
  - **Các nút lệnh:**
    - **`ARM` / `DISARM`:** Mở khóa hoặc khóa động cơ khi bay.
    - **`DEV: OFF / ON`:** Chế độ kiểm tra hướng nghiêng tự động (chỉ bật khi đang `DISARMED` và IMU đã hiệu chỉnh). Khi bật **`DEV: ON`**, drone nằm phẳng thì 4 motor đứng yên (`0%`); nghiêng khung về hướng động cơ nào (`> 3.5°`) thì động cơ phía đó tự bật và tăng ga tỉ lệ theo góc nghiêng (giới hạn an toàn tối đa `40%`, nghiêng quá `65°` hoặc mất kết nối `800ms` tự ngắt).
    - **`CALIB IMU`:** Hiệu chỉnh lại điểm 0 của gyro (chỉ dùng khi đang `DISARMED`, không bật `DEV`, và đặt drone trên mặt phẳng đứng yên).
    - **`BEEP: ON/OFF`:** Bật/tắt âm thanh cảnh báo sóng yếu trên điện thoại (ở góc trên cột phải).
    - **`ZERO`:** Đưa ngay `BASE`, `BOOST`, Joystick, `YAW` và các thanh test motor về `0`.
    - **`SETTINGS`:** Mở bảng cấu hình PID, Trim, Expo, hướng cảm biến `IMU Yaw°` và Motor Test.
    - **`EMERGENCY STOP`:** Nút đỏ khẩn cấp — cắt toàn bộ 4 motor ngay lập tức (hoạt động từ mọi thiết bị đang kết nối).

### Bước 3: Quy trình bay thử an toàn
1. Đặt drone trên mặt phẳng ngang, kiểm tra trên web thấy **`WS: LIVE`** và **`IMU: OK`**. Nếu vừa di chuyển drone lúc bật nguồn, bấm **`CALIB IMU`** và chờ ~1 giây.
2. Đảm bảo **`BASE` = `0%`**, bấm nút **`ARM`** (huy hiệu chuyển sang **`ARMED`**, nút đổi sang **`DISARM`**).
   > *Lưu ý: Nếu kéo `BASE` hoặc `BOOST` khi chưa `ARM`, động cơ sẽ không quay và màn hình sẽ nhắc nháy viền vàng ở nút `ARM`.*
3. Kéo nhẹ **`BOOST`** hoặc **`BASE`** lên `> 6%` để cả 4 động cơ cùng chạy và kiểm tra phản ứng cân bằng khi nghiêng tay nhẹ (nếu test không cánh) hoặc cho cất cánh thấp `20–30 cm` ở nơi thoáng.

---

## 3. Giải Thích Các Thông Số Trong `SETTINGS`

Tất cả thông số nhóm 1 & 2 chỉ lưu được khi drone đang **`DISARMED`**. Sau khi chỉnh xong, bấm **`SAVE TO ESP32 NVS`** để lưu vĩnh viễn vào bộ nhớ flash (không bị mất khi rút pin).

### Nhóm 1: PID & Giới Hạn An Toàn

| Thông số | Mặc định | Giới hạn | Tác dụng & Hướng dẫn chỉnh |
| :--- | :---: | :---: | :--- |
| **`Kp R/P`** | **`0.65`** | `0.0 – 5.0` | Độ nhạy cân bằng Roll/Pitch. Drone yếu/lắc chậm thì tăng nhẹ (`+0.05`); rung lắc nhanh thì giảm xuống. |
| **`Ki R/P`** | **`0.08`** | `0.0 – 2.0` | Lực bù sai số tích lũy lâu dài (giúp giữ thăng bằng khi lệch tâm nhẹ hoặc gió nhẹ). |
| **`Kd R/P`** | **`0.14`** | `0.0 – 2.0` | Độ hãm/giảm chấn theo tốc độ góc gyro, dập dao động và chống vọt lố. |
| **`Kp Yaw`** | **`0.25`** | `0.0 – 3.0` | Độ giữ hướng xoay Yaw, chống drone tự xoay vòng quanh trục đứng. |
| **`Max Thr %`** | **`70`** | `20 – 100` | Trần ga tập thể tối đa (%) — giới hạn công suất đỉnh để dễ kiểm soát khi mới bay thử. |

### Nhóm 2: Trim & Độ Mượt Tay Cầm (`Expo`)

| Thông số | Mặc định | Giới hạn | Tác dụng & Hướng dẫn chỉnh |
| :--- | :---: | :---: | :--- |
| **`Roll Trim°`** | **`0.0`** | `-10.0°` .. `+10.0°` | Bù trôi **trái / phải** khi drone bị lệch trọng tâm nhẹ. |
| **`Pitch Trim°`** | **`0.0`** | `-10.0°` .. `+10.0°` | Bù trôi **tiến / lùi**. |
| **`Yaw Trim`** | **`0.0`** | `-30.0` .. `+30.0` (`°/s`) | Bù lực xoắn làm mũi drone tự xoay nhẹ khi thả thanh Yaw. |
| **`Expo (0-0.7)`** | **`0.30`** | `0.0 – 0.7` | Làm mịn phản hồi quanh tâm Joystick & Yaw (`0.0` = tuyến tính; `0.30` = êm ở vùng tâm, nhạy dần ra biên). |
| **`IMU Yaw°`** | **`180°`** | `0° / 90° / 180° / 270°` | Góc xoay ngang của mạch MPU-6050 so với mũi drone (`180°` khớp đúng chiều nghiêng thực tế trên khung). |

### Nhóm 3: Kiểm Tra Từng Động Cơ (`Individual Motor Test`)
- Gồm 4 thanh trượt **`M1 FL`**, **`M2 FR`**, **`M4 RL`**, **`M3 RR`** (`0 – 40%`), chỉ hoạt động khi **`DISARMED`** và không đang `CALIB IMU`.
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

## 5. Biên Dịch & Nạp Firmware (PlatformIO)

```bash
# Biên dịch firmware
pio run

# Nạp firmware qua cổng Serial (thay COM11 bằng cổng thực tế)
pio run -t upload --upload-port COM11

# Mở Serial Monitor 115200 baud để xem log khởi động & trạng thái ARM/Failsafe
pio device monitor -b 115200 -p COM11
```
#   c o r e l e s s _ m o t o r _ f c 
 
 