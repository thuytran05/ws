---
name: debug-bringup
description: >-
  Quy trình chẩn đoán xuyên tầng bringup robot thật nối firmware.ino, esp32s3_config.h, GY-85 IMU,
  bringup.launch.py, default_robot.launch.py và ekf.yaml. Phân biệt rõ từng mốc: Agent mở cổng, tạo session,
  tạo publisher, có dữ liệu mới và EKF trễ. Đo trước khi sửa.
  Kích hoạt khi người dùng nhắc tới: bringup lỗi, xe chỉ hiện hai dòng xanh, bringup không lên odom/imu,
  EKF không có dữ liệu lúc bringup, lỗi kết nối ESP32 với bringup, hoặc debug bringup.
  Yêu cầu mở đủ hai folder ws và ros2_ws.
---

# Skill: Debug Bringup (Xuyên 2 Repo: `ws` + `ros2_ws`)

- **Yêu cầu workspace:** **Bắt buộc mở đủ 2 folder** `/home/thuytran/ws` và `/home/thuytran/ros2_ws`.
- **Nguyên tắc:** **Đo trước khi sửa.** Không coi việc nhận diện Skill là quyền tự động thao tác phần cứng.
- **Điều kiện an toàn bắt buộc cho debug bringup (Cấp B — Stationary hardware testing):**
  - Robot đứng yên; **nguồn công suất động cơ được cô lập**.
  - Giữ kết nối tín hiệu driver, encoder và IMU; ESP32-S3 dùng **USB Native** (`/dev/ttyACM0`).
  - Không phát `/cmd_vel`, không tự chạy calibration động cơ, không tự chạy Nav2 hoặc teleop, không chạy đồng thời serial monitor và `micro_ros_agent`.
  - **Bảo toàn thông số hiệu chỉnh chính thức:** Giữ nguyên toàn bộ biểu thức `#define BATTERY_ADJUST(v) ((v) * ((68 + 20) / 20) / 1020.25)` trong `esp32s3_config.h` (không hoàn tác về `1000.0`).

## 1. Các file cần đối chiếu đồng thời
- Phía `ros2_ws`:
  - `src/linorobot2_hardware/firmware/src/firmware.ino`
  - `src/linorobot2_hardware/config/custom/esp32s3_config.h`
  - `src/linorobot2_hardware/firmware/platformio.ini` (`[env:esp32s3]`)
- Phía `ws`:
  - `src/linorobot2/linorobot2_bringup/launch/bringup.launch.py`
  - `src/linorobot2/linorobot2_bringup/launch/default_robot.launch.py`
  - `src/linorobot2/linorobot2_base/config/ekf.yaml`

## 2. Phễu chẩn đoán 5 mốc (Phân biệt chính xác lỗi ở tầng nào)
1. **Mốc 1 — Agent mở cổng serial:**
   - Khớp cổng `base_serial_port` (`/dev/ttyACM0`), `micro_ros_baudrate` (`921600`) và quyền thiết bị trong container (`--privileged`, `/dev` mount).
   - Nếu Agent chỉ in 2 dòng mở cổng (thường thấy dạng "chỉ hiện hai dòng xanh") rồi im lặng -> chưa qua Mốc 2.
2. **Mốc 2 — Session XRCE-DDS & Node `/esp32s3`:**
   - Phối hợp skill `micro-ros-debugging`: kiểm tra `create_client`, `create_session`, `rmw_uros_ping_agent`, khả năng ESP32 kẹt trong `setup()` (ví dụ I2C `USE_GY85_IMU` tại `SDA=8, SCL=9` @ 400 kHz). Lưu ý toàn bộ hệ thống (gồm micro-ROS firmware) nhắm tới **ROS 2 Jazzy**; không mặc định có distro mismatch nếu chưa kiểm chứng dependency/cache build thực tế.
3. **Mốc 3 — Tạo Publisher đầy đủ (`createEntities`):**
   - Kiểm tra `ros2 node info /esp32s3`: đã có đủ `/odom/unfiltered`, `/imu/data` (hoặc `/imu/data_raw` + `/imu/mag`), `/battery`, `/cmd_vel` chưa.
   - **Điểm cần đối chiếu bắt buộc:** `firmware.ino` (dòng 357–361) publish `imu/data_raw` nếu **không** định nghĩa `USE_FAKE_MAG`, và publish `imu/data` nếu có `USE_FAKE_MAG`; trong khi `bringup.launch.py` mặc định `madgwick:=false` và `ekf.yaml` subscribe `imu0: imu/data`!
4. **Mốc 4 — Có dữ liệu mới (Fresh Data & Rate & Timestamp):**
   - Đo thực tế bằng `ros2 topic hz` (phân biệt chu kỳ cấu hình với tần số đo thực tế; không áp dụng 50 Hz cho mọi topic):
     - `/odom/unfiltered` và `/imu/data` (hoặc `/imu/data_raw`): cấu hình dự kiến `50 Hz` (`firmware.ino` khởi tạo timer qua `const unsigned int control_timeout = 20;` và `RCL_MS_TO_NS(control_timeout)`).
     - `/battery`: `BATTERY_TIMER = 2000` ms, khoảng `0.5 Hz`.
   - Kiểm tra `ros2 topic echo --once` xem `header.stamp` đã đồng bộ (`syncTime()`) hay đang là 0 / lệch lớn so với ROS clock.
5. **Mốc 5 — EKF (`ekf_filter_node`) xuất `/odom` và TF `odom -> base_footprint`:**
   - Phối hợp skill `robot-localization`: đo độ trễ giữa lúc `/odom/unfiltered` + `/imu/data` xuất hiện với lúc `/odom` và TF `odom -> base_footprint` bắt đầu publish.

## 3. Xử lý thất bại & Rollback
- Không sửa đồng thời cả firmware lẫn launch/EKF trong một bước. Sửa từng phía theo đúng mốc bị chặn, đo lại bằng cùng bộ lệnh baseline.
- Giữ nguyên phương án rollback nếu cần nạp firmware (chỉ nạp khi người dùng xác nhận).

## 4. Đầu ra chuẩn
- Bảng 5 mốc (Mốc 1 -> Mốc 5) với trạng thái `PASS`/`FAIL`/`BLOCKED`/`NOT TESTED`, số đo tần số/timestamp thực tế, nguyên nhân `CONFIRMED`/`PROBABLE`, và đề xuất sửa tối thiểu.
