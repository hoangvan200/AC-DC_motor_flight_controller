# Báo cáo đánh giá các thuật toán và tính năng Flight Controller

**Repository:** `hoangvan200/coreless_motor_fc`  
**Nhánh/commit được rà soát:** `main` — `98185b3`  
**Phạm vi:** đọc mã nguồn và tài liệu hiện có; không sửa firmware. Báo cáo tập trung vào điều khiển bay, nhận thức trạng thái bay và an toàn. Đây là đánh giá tĩnh, chưa build hoặc thử nghiệm trên phần cứng.

## 1. Tóm tắt điều hành

Firmware hiện có một bộ **ổn định tư thế góc (attitude stabilization)** cơ bản: MPU6050 kết hợp gyro/accelerometer qua complementary filter, PID cho roll/pitch và điều khiển yaw theo tốc độ, mixer Quad-X, điều khiển ga qua giao diện WebSocket, watchdog liên kết và một số ngắt an toàn.

Tuy nhiên, đây **chưa phải autopilot có giữ độ cao hoặc giữ vị trí**. Mã hiện không ước lượng độ cao/tọa độ/tốc độ bay, không có vòng điều khiển độ cao/vị trí, và không có thuật toán tự cất cánh nhanh. Cơ chế “Soft Auto-Land” đang giảm ga theo một tốc độ cố định khi mất liên kết; nó không đo độ cao và không xác nhận đã chạm đất. “Kiểm tra đang rơi” cũng chưa được triển khai thành trạng thái/cảnh báo riêng.

Một số khả năng có thể bổ sung bằng phần cứng đang có, nhưng các chức năng giữ vị trí/độ cao đáng tin cậy cần thêm cảm biến phù hợp. Không nên mô tả các chức năng thiếu này như đã được hỗ trợ chỉ vì có PID cân bằng tư thế hoặc failsafe.

## 2. Tình trạng theo tính năng

| Tính năng | Tình trạng trong firmware | Nhận xét |
|---|---|---|
| Ổn định góc roll/pitch | **Có, mức cơ bản** | Vòng lặp danh nghĩa 200 Hz; góc từ complementary filter MPU6050; PID góc được trộn vào bốn motor. Cần kiểm tra dấu phản hồi, mixer và độ rung thực tế trên khung. |
| Giữ hướng yaw | **Một phần** | Điều khiển yaw theo tốc độ gyro với `kp_yaw`; không thấy ước lượng heading tuyệt đối từ magnetometer. Vì vậy không thể bảo đảm giữ hướng tuyệt đối lâu dài; gyro có thể drift. |
| Giữ độ cao / altitude hold | **Chưa có** | Không thấy barometer, rangefinder hoặc cảm biến độ cao; không có bộ ước lượng độ cao, setpoint độ cao hay vòng điều khiển ga theo độ cao. Ga `BASE/BOOST` là lệnh người lái, không phải giữ độ cao. |
| Giữ vị trí / position hold | **Chưa có** | Không thấy GPS, optical flow, vision hay định vị ngoài; không có ước lượng tọa độ/vận tốc ngang hoặc vòng điều khiển vị trí. MPU6050 đơn lẻ không cung cấp vị trí tuyệt đối ổn định do sai số tích phân tăng nhanh. |
| Giữ vận tốc ngang | **Chưa có** | Không có cảm biến vận tốc/định vị ngang và bộ điều khiển velocity. |
| Cất cánh nhanh / tự động | **Chưa có** | Không thấy trình tự takeoff, setpoint độ cao, ramp/trajectory theo độ cao hay xác nhận đã rời mặt đất. Giới hạn tăng ga trong mã hiện là slew-rate khoảng 80 điểm phần trăm/giây; không phải thuật toán cất cánh nhanh. Có thể lập trình tăng ga nhanh hơn với phần cứng hiện tại, nhưng đó sẽ là điều khiển open-loop và có rủi ro lớn nếu không có đo độ cao. |
| Phát hiện đang rơi / free-fall | **Chưa có như tính năng riêng** | MPU6050 cung cấp accelerometer, nhưng mã chỉ dùng độ lớn gia tốc để quyết định có áp dụng hiệu chỉnh góc hay không. Không thấy ngưỡng/thời gian xác nhận free-fall, trạng thái rơi, cảnh báo hoặc hành động phục hồi tương ứng. Chỉ phát hiện gia tốc gần 0 cũng không đủ để phân biệt chắc chắn rơi tự do với lỗi cảm biến/rung/đứt dây. |
| Hạ cánh tự động khi mất liên kết | **Có giảm ga theo thời gian, không có hạ cánh theo độ cao** | Khi watchdog quá hạn, đặt tư thế mục tiêu về 0 và giảm ga khoảng 18 điểm phần trăm/giây đến ngưỡng rồi disarm. Không có cảm biến để biết máy bay còn cao bao nhiêu, đang rơi hay đã chạm đất; do đó không thể đảm bảo đây là soft landing thực sự. |
| E-STOP / cắt khi nghiêng lớn / lỗi IMU | **Có trong mã** | E-STOP cắt motor; có ngưỡng nghiêng và ngắt khi trạng thái IMU không còn hợp lệ. Cần xác nhận thời gian đáp ứng và trạng thái đầu ra bằng kiểm thử phần cứng. |
| Mất telemetry / link watchdog | **Có trong mã** | Watchdog 800 ms và xử lý đóng WebSocket; hành vi cụ thể khác nhau giữa disarmed/armed/DEV. Nên thử các trường hợp rớt Wi‑Fi, đóng tab, điện thoại tắt màn hình và tái kết nối. |
| Giám sát pin / cảnh báo điện áp thấp | **Không thấy triển khai** | Không thấy đầu vào ADC/đo điện áp pin hoặc cảnh báo low-battery trong mã. Cần xác nhận schematic có mạch chia áp/đầu vào phù hợp; nếu chưa có thì phải bổ sung phần cứng. |
| GPS return-to-home / geofence | **Không hỗ trợ với cấu hình hiện tại** | Không thấy GPS hoặc dữ liệu vị trí; cần module GPS và chiến lược định vị phù hợp trước khi triển khai. |
| Motor RPM / phát hiện motor hỏng | **Không thấy phản hồi RPM** | Mã xuất PWM nhưng không thấy tachometer/ESC telemetry. Với motor coreless và MOSFET hiện tại, phát hiện motor mất lực đáng tin cậy có thể cần cảm biến/dữ liệu bổ sung. |

## 3. Giới hạn do phần cứng hiện tại

Theo README và mã nguồn, cấu hình chính gồm ESP32, MPU6050, bốn motor coreless 8520 điều khiển bằng MOSFET và Wi‑Fi SoftAP.

- **MPU6050** hỗ trợ đo gia tốc và tốc độ góc, đủ làm đầu vào cho ước lượng tư thế cơ bản. Nó không đo độ cao hoặc vị trí; tích phân gia tốc để suy ra vị trí sẽ drift nhanh và không phù hợp làm position hold độc lập.
- **Altitude hold** thực tế cần ít nhất barometer; bay gần mặt đất hoặc cần độ cao tương đối chính xác thường cần thêm rangefinder (ToF/sonar phù hợp) và hợp nhất cảm biến.
- **Position hold** cần nguồn quan sát chuyển động/vị trí ngang như GPS ở môi trường ngoài trời, hoặc optical flow/camera kết hợp đo khoảng cách ở môi trường phù hợp. Chỉ thêm thuật toán mà không có các phép đo này không tạo ra khả năng giữ vị trí đáng tin cậy.
- **Heading hold tuyệt đối** thường cần magnetometer đã hiệu chuẩn hoặc một nguồn heading khác. Không thấy phần cứng/mã magnetometer trong cấu hình được rà soát.
- **Giám sát pin** cần đường đo VBAT an toàn vào ADC (thường qua mạch chia áp và lọc); phải kiểm tra sơ đồ trước khi kết luận có thể bổ sung bằng firmware đơn thuần.
- **Phát hiện rơi** có thể thử xây dựng từ accelerometer sẵn có, nhưng cần thuật toán lọc, xác nhận theo thời gian, kiểm tra lỗi cảm biến và thử nghiệm an toàn. Việc phục hồi từ trạng thái rơi còn phụ thuộc mức ga, hướng khung, độ cao và khả năng motor; không nên tự động tăng ga chỉ dựa trên một mẫu gia tốc.

### 3.1. Có thể phát triển với phần cứng đang có

Các mục dưới đây không đòi hỏi thêm cảm biến theo cấu hình đã mô tả (ESP32, MPU6050, bốn motor/MOSFET, Wi‑Fi). “Có thể phát triển” không đồng nghĩa đã có trong firmware hoặc đã an toàn để bay; các thay đổi điều khiển motor đều cần kiểm thử có kiểm soát.

| Khả năng có thể bổ sung bằng firmware | Dữ liệu/phần cứng hiện có | Giới hạn cần ghi rõ |
|---|---|---|
| **Rate mode**: người lái đặt tốc độ quay roll/pitch thay vì góc nghiêng | Gyro 3 trục MPU6050 và đầu vào joystick | Không tạo giữ vị trí/độ cao; phải hiệu chỉnh gyro, kiểm tra dấu trục và giới hạn góc/tốc độ. |
| **Cải thiện angle mode**: anti-windup, xử lý bão hòa mixer, lọc gyro, giới hạn setpoint và kiểm soát chuyển chế độ | Gyro + accelerometer MPU6050; trạng thái PWM hiện có | Có thể cải thiện chất lượng điều khiển tư thế, nhưng không thay thế estimator vị trí hoặc cảm biến độ cao. |
| **Yaw-rate hold** và giảm drift do bias gyro | Tốc độ góc Z của MPU6050 và hiệu chỉnh bias khi calibration | Giữ tốc độ quay gần setpoint, không phải giữ heading tuyệt đối; heading vẫn drift theo thời gian. |
| **Takeoff assist / tăng ga theo profile open-loop** (ramp, giới hạn thời gian, thao tác xác nhận của người lái) | ESP32 có thể tạo profile PWM; người lái cung cấp lệnh ga | Không biết đã rời đất, độ cao hiện tại hay tốc độ lên; không thể gọi là tự cất cánh theo độ cao. Tăng ga nhanh có thể gây lật/vọt cao và cần thử nghiệm cực kỳ thận trọng. |
| **Cảnh báo/trạng thái nghi rơi hoặc va chạm** dựa trên gia tốc gần 0g hoặc gia tốc đột biến | Accelerometer 3 trục MPU6050 | Chỉ là heuristic; rung motor, va đập, lỗi I2C hoặc mất nguồn có thể gây nhầm. Không thể xác định độ cao hay bảo đảm phục hồi. Nên bắt đầu bằng ghi nhận/cảnh báo, chưa tự động “cứu” bằng tăng ga. |
| **Phát hiện lỗi cảm biến và chất lượng dữ liệu tốt hơn** (timeout, dữ liệu bất thường, giá trị đứng yên/lặp lại, bias vượt giới hạn) | Kết quả đọc I2C, gia tốc và gyro MPU6050 | Có thể phát hiện một số lỗi điện tử/phần mềm; không phát hiện chắc chắn motor mất lực hoặc vị trí/độ cao sai nếu không có phép đo tương ứng. |
| **Phát hiện motor command bất thường / kiểm tra đầu ra** (ga bão hòa, lệch lệnh giữa motor, log duty) | Lệnh PWM và mixer hiện có | Chỉ giám sát lệnh được phát, không đo motor có quay hay tạo lực thực tế; muốn RPM/độ khỏe motor cần cảm biến hoặc telemetry bổ sung. |
| **Cải thiện failsafe theo trạng thái điều khiển** (mất heartbeat, sensor fault, giới hạn nghiêng, timeout chế độ thử motor) | Watchdog hiện có, IMU, trạng thái arm/DEV và PWM | Failsafe có thể dừng motor hoặc chuyển hành vi đã định trước; không thể thực hiện landing theo độ cao nếu không đo độ cao. |
| **Chế độ test/arming checklist, log telemetry và tự kiểm tra khi khởi động** | ESP32, IMU, Wi‑Fi/WebSocket và NVS | Có thể phát hiện một số lỗi khởi tạo/cấu hình; không chứng minh được phần cứng công suất, pin hoặc motor hoạt động khỏe nếu không có phép đo bổ sung. |
| **Cất cánh thủ công mượt hơn** với giới hạn ramp có thể cấu hình và lệnh BOOST có dead-man/timeout | Thanh ga WebSocket và motor PWM hiện có | Đây là trợ giúp thao tác ga cho người điều khiển, không phải takeoff tự động có phản hồi; cần tránh nhầm với altitude hold. |

**Có điều kiện, cần xác minh sơ đồ trước khi coi là không cần phần cứng mới:** cảnh báo điện áp pin chỉ làm được nếu đã có đường VBAT qua chia áp/bảo vệ đến chân ADC ESP32. Không được nối pin LiPo trực tiếp vào GPIO/ADC. Nếu schematic hiện tại không có mạch đo này thì cần bổ sung linh kiện và dây nối.

### 3.2. Không thể làm đáng tin cậy chỉ bằng phần cứng hiện có

- **Giữ vị trí/tọa độ hoặc vận tốc ngang:** cần cảm biến chuyển động/vị trí như GPS hoặc optical flow/vision; MPU6050 không đủ vì sai số tích phân gia tốc trôi nhanh.
- **Giữ độ cao, xác nhận cất cánh/chạm đất và hạ cánh theo độ cao:** cần barometer và/hoặc rangefinder phù hợp cùng estimator; thay đổi ramp ga đơn thuần không cung cấp phản hồi độ cao.
- **Return-to-home/geofence:** cần định vị; heading có tham chiếu tuyệt đối cũng cần magnetometer hoặc nguồn heading phù hợp.
- **Phát hiện motor thực sự không quay/mất lực bằng RPM:** cần phản hồi RPM/telemetry hoặc cảm biến phù hợp; chỉ nhìn duty PWM không cho biết lực đẩy.

## 4. Các khoảng trống và rủi ro cần ưu tiên

### P0 — Trước khi bay có người/đồ vật ở gần

1. **Không quảng bá “auto-land” như hạ cánh có kiểm soát độ cao.** Đổi tên/ghi rõ đây là giảm ga khi mất liên kết, hoặc bổ sung đo độ cao và bộ điều khiển hạ cánh sau khi được kiểm chứng.
2. **Xác minh chiều điều khiển vòng ổn định.** Khi khung nghiêng, PID phải tạo mô-men chống lại độ nghiêng; sai dấu ở IMU, motor map hoặc mixer có thể làm hệ thống lật nhanh. Thử cánh tháo rời, kiểm tra từng trục và chiều motor trước mọi thử bay.
3. **Xác minh kiểm soát ga khi mất liên kết.** Hạ ga tuyến tính theo thời gian có thể làm drone mất lực nâng trước khi gần đất hoặc vẫn duy trì lực nâng quá lâu; kết quả phụ thuộc tải và pin.
4. **Bảo vệ quyền điều khiển.** SoftAP đang mở và lệnh E-STOP nhận từ mọi client là hữu ích như một cơ chế dừng, nhưng mạng mở cũng cho phép người ở gần kết nối và có thể gửi lệnh khi quyền điều khiển chưa bị khóa. Cần giới hạn truy cập trước khi sử dụng ngoài bãi thử kín.

### P1 — Tăng năng lực điều khiển và khả năng quan sát

1. Tách rõ **angle mode**, **rate mode** và mục tiêu yaw; kiểm tra, ghi log đơn vị và dấu của từng trục.
2. Thêm bộ lọc/ước lượng trạng thái có kiểm tra chất lượng cảm biến; giới hạn tích phân, chống windup và xử lý bão hòa motor rõ ràng.
3. Thêm đo điện áp pin nếu schematic cho phép, cảnh báo nhiều mức và chính sách failsafe được xác định rõ.
4. Bổ sung log dữ liệu điều khiển/IMU/failsafe để chẩn đoán dao động, sụt áp và lỗi liên kết.
5. Xây dựng kiểm thử mô phỏng hoặc kiểm thử bàn cho mixer, chiều phản hồi, bão hòa ga, watchdog và trạng thái E-STOP.

### P2 — Các chức năng cần phần cứng/cảm biến bổ sung

1. **Altitude hold / altitude-aware landing:** barometer (và rangefinder khi cần bay thấp), ước lượng độ cao/tốc độ đứng, vòng điều khiển độ cao, giới hạn gia tốc đứng và kiểm thử hạ cánh.
2. **Position hold:** GPS ngoài trời hoặc optical flow/vision kết hợp rangefinder; ước lượng vận tốc/vị trí và bộ điều khiển position → velocity → attitude.
3. **Return-to-home/geofence:** chỉ sau khi có định vị, heading đủ tin cậy, giám sát pin và xử lý mất GPS; cần định nghĩa hành vi khi home chưa được xác lập.
4. **Phát hiện rơi:** dùng gia tốc 3 trục kết hợp trạng thái motor/ga, lọc và xác nhận theo thời gian; đưa ra cảnh báo/trạng thái riêng trước khi cân nhắc hành động tự động.

## 5. Đề xuất lộ trình phát triển

1. **Đóng băng baseline và kiểm thử an toàn:** build đúng toolchain, xác nhận pinout, motor order, hướng quay, dấu trục, E-STOP, watchdog, mất IMU và rớt Wi‑Fi. Mọi thử nghiệm ban đầu tháo cánh.
2. **Hoàn thiện ổn định tư thế:** xác nhận vòng PID và bộ lọc ở nhiều mức ga, thêm log, kiểm tra bão hòa mixer/anti-windup và tránh thay đổi nhiều thông số cùng lúc.
3. **Thêm nhận thức pin và trạng thái lỗi:** đo pin nếu mạch hỗ trợ, cảnh báo rõ ràng, phân loại lỗi sensor/link/power và chính sách disarm/failsafe có tài liệu.
4. **Chọn cảm biến theo mục tiêu:** barometer/rangefinder cho độ cao; GPS hoặc optical flow/vision cho vị trí; magnetometer nếu cần heading tuyệt đối. Xác minh giao tiếp, nguồn, trọng lượng và bố trí cơ khí.
5. **Phát triển từng vòng điều khiển:** altitude/vertical speed trước; sau đó velocity ngang; cuối cùng position hold. Mỗi bước cần giới hạn setpoint, chế độ degrade khi mất sensor và kiểm thử có dây/không cánh trước bay tự do.
6. **Chỉ thêm auto-takeoff/landing sau khi đo được độ cao:** dùng profile setpoint có giới hạn gia tốc/jerk, kiểm tra điều kiện arm, xác nhận cất cánh/chạm đất và có E-STOP độc lập.

## 6. Kết luận

Firmware hiện tại nên được mô tả là **bộ điều khiển ổn định tư thế góc với điều khiển thủ công và một số failsafe cơ bản**, không phải hệ thống giữ độ cao/vị trí hay autopilot hoàn chỉnh. Thuật toán cất cánh nhanh và phát hiện rơi chưa thấy được triển khai. Một số tính năng an toàn có thể cải thiện bằng firmware, nhưng altitude hold, position hold, landing theo độ cao và return-to-home đòi hỏi cảm biến/phần cứng bổ sung và kiểm chứng thực nghiệm.

**Giới hạn đánh giá:** không chạy được build trong môi trường rà soát do chưa cài PlatformIO; không thực hiện mô phỏng, kiểm tra điện, hoặc bay thử. Nội dung này là đánh giá kỹ thuật mã nguồn, không phải chứng nhận an toàn bay.
