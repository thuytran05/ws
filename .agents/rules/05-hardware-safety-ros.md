---
trigger: always_on
description: Quy tắc an toàn phần cứng tối thiểu cho mọi phiên làm việc liên quan robot thật
---

# An toàn Phần cứng (Hardware Safety)

- **Phân biệt 4 cấp độ kiểm thử:**
  - **A. Static analysis và build** (phân tích mã nguồn, biên dịch kiểm chứng — không tác động phần cứng).
  - **B. Stationary hardware testing** (kiểm thử phần cứng đứng yên — mức tối đa mặc định nếu chưa có xác nhận thêm).
  - **C. Firmware upload và reset** (chỉ thực hiện khi người dùng yêu cầu và xác nhận).
  - **D. Motion testing** (chuyển động có giám sát — chỉ thực hiện khi người dùng yêu cầu và xác nhận).
- **Không coi việc nhận diện một Skill là quyền được tự động thực hiện thao tác phần cứng.** Không tự ý phát lệnh chuyển động (`/cmd_vel`), chạy calibration động cơ, chạy Nav2 hoặc teleop, cấp công suất động cơ, tắt watchdog hoặc nạp firmware khi chưa được người dùng giao và xác nhận.
- **Điều kiện an toàn cho nhiệm vụ debug bringup (Cấp B — đứng yên):**
  - Robot đứng yên; **nguồn công suất động cơ được cô lập**.
  - Giữ kết nối tín hiệu driver, encoder và IMU; ESP32-S3 sử dụng **USB Native** (`/dev/ttyACM0`).
  - Không phát lệnh chuyển động, không tự chạy calibration động cơ, không tự chạy Nav2 hoặc teleop.
- Trước bất kỳ thao tác ở Cấp C hoặc Cấp D:
  1. Xác minh đúng thiết bị/cổng (`/dev/ttyACM*`, `/dev/ttyUSB*`, camera, LiDAR).
  2. Xác nhận điều kiện vật lý an toàn với người dùng (kê bánh lên khỏi mặt đất nếu thử quay bánh, công tắc nguồn/E-stop sẵn sàng, không gian xung quanh thông thoáng).
  3. Xác nhận đã có bản backup/rollback sẵn sàng.
- **Không dùng đồng thời serial monitor và micro-ROS Agent** trên cùng một cổng serial (dễ khóa cổng, hỏng gói tin XRCE-DDS hoặc gây lỗi kết nối giả).
- **Bảo toàn thông số hiệu chỉnh đã xác nhận:** Giữ nguyên biểu thức `#define BATTERY_ADJUST(v) ((v) * ((68 + 20) / 20) / 1020.25)` trong `ros2_ws/src/linorobot2_hardware/config/custom/esp32s3_config.h` (không khôi phục về `1000.0`).
- Nếu phát hiện hành vi bất thường trên robot thật, ưu tiên dừng an toàn, lưu log và báo cáo trước khi thử lại.
