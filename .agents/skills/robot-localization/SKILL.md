---
name: robot-localization
description: >-
  Quy trình phân tích và chẩn đoán EKF (robot_localization / ekf_filter_node): /imu/data, /odom/unfiltered, /odom,
  timestamp, TF (odom -> base_footprint), covariance, tần số 50 Hz, hành vi lúc startup so với runtime,
  và phân biệt thời gian xử lý callback với độ trễ truyền dữ liệu.
  Kích hoạt khi người dùng nhắc tới: EKF, robot_localization, ekf.yaml, EKF trễ lúc khởi động, /odom không lên,
  TF odom -> base_footprint lỗi, timestamp lệch, covariance IMU/odom, hoặc trôi hướng yaw/vị trí.
  Yêu cầu mở đủ hai folder ws và ros2_ws.
---

# Skill: Robot Localization & EKF Diagnostics (Xuyên 2 Repo: `ws` + `ros2_ws`)

- **Yêu cầu workspace:** **Bắt buộc mở đủ 2 folder** `/home/thuytran/ws` (`ekf.yaml`, `bringup.launch.py`) và `/home/thuytran/ros2_ws` (`firmware.ino`, `esp32s3_config.h`, `odometry.cpp`, `imu`).
- **Nguyên tắc:** Đo timestamp, tần số và độ trễ trước khi chỉnh `ekf.yaml` hay `firmware.ino`.

## 1. Cấu hình hiện tại cần đối chiếu (`CONFIRMED`)
- `ws/src/linorobot2/linorobot2_base/config/ekf.yaml`:
  - `frequency: 50.0`, `two_d_mode: true`, `publish_tf: true`.
  - Frames: `map_frame: map`, `odom_frame: odom`, `base_link_frame: base_footprint`, `world_frame: odom`.
  - `odom0: odom/unfiltered` -> fuse `vx, vy, vyaw` (hàng 3: `[true, true, false]`, hàng 4: `[false, false, true]`).
  - `imu0: imu/data` -> fuse `vyaw` (hàng 4: `[false, false, true]`).
  - Remapping trong `bringup.launch.py`: `odometry/filtered` -> `/odom`.
- `ros2_ws/src/linorobot2_hardware/config/custom/esp32s3_config.h` & `firmware.ino`:
  - `ACCEL_COV`, `GYRO_COV`, `ORI_COV`, `POSE_COV`, `TWIST_COV`.
  - Timer điều khiển: `firmware.ino:79` có `#define CONTROL_TIMER 20`, nhưng timer thực tế được khởi tạo tại `firmware.ino:415-419` bằng `const unsigned int control_timeout = 20;` và `RCL_MS_TO_NS(control_timeout)` (dự kiến 50 Hz cho `/odom/unfiltered` và `/imu/*`; phân biệt chu kỳ cấu hình với tần số đo thực tế; `/battery` ở `BATTERY_TIMER = 2000` ms ~ `0.5 Hz`).

## 2. Bước kiểm tra & Phân tách nguyên nhân
1. **Kiểm tra đầu vào EKF (Topic, Frame, Covariance):**
   - Xác nhận cả `/odom/unfiltered` và `/imu/data` đều có dữ liệu thật, không NaN/Inf, covariance đường chéo > 0 cho các trục đang fuse (`vx`, `vy`, `vyaw`).
   - Xác minh `header.frame_id` và `child_frame_id` khớp `odom` / `base_footprint` / `imu_link` và tồn tại TF tĩnh `base_footprint -> base_link -> imu_link` từ `robot_state_publisher`.
2. **Phân biệt Startup vs Runtime:**
   - **Startup:** Kiểm tra độ trễ khởi tạo `syncTime()` của micro-ROS, thời điểm `ekf_filter_node` nhận bản tin đầu tiên có timestamp hợp lệ, và cảnh báo `Failed to meet update rate` hoặc `Transform from ... unavailable` trong log EKF.
   - **Runtime:** Kiểm tra jitter chu kỳ 20 ms (`ros2 topic hz -w 100`), gián đoạn gói tin serial, hoặc hiện tượng `vyaw` giữa `odom0` và `imu0` mâu thuẫn nhau (ngược dấu hoặc lệch scale).
3. **Phân biệt Thời gian Callback vs Độ trễ Truyền (Transport Latency):**
   - So sánh `now() - msg.header.stamp` (độ trễ đầu-cuối + lệch đồng hồ) với khoảng cách giữa 2 message liên tiếp (`delta_stamp` vs `delta_arrival_wall_time`).
   - Nếu `delta_stamp` đều 20 ms nhưng `now() - stamp` lớn cố định -> lệch `syncTime()` hoặc trễ serial/buffer.
   - Nếu `delta_stamp` nhảy giật (> 20 ms) -> `controlCallback` bị nghẽn (ví dụ đọc I2C chậm, blocking trong `loop()`, hoặc CPU/bus bận).

## 3. Xử lý thất bại & Rollback
- Không tùy tiện tắt `imu0` hay tăng `transform_tolerance` để che lỗi lệch clock/TF.
- Mọi thay đổi trong `ekf.yaml` phải kiểm chứng bằng log trước/sau trên cả trạng thái đứng yên và chuyển động ngắn có giám sát.

## 4. Đầu ra chuẩn
- Bảng số đo: tần số `/odom/unfiltered`, `/imu/data`, `/odom`; độ trễ `now - stamp`; trạng thái TF `odom -> base_footprint`; phân loại nguyên nhân (Startup / Runtime / Callback / Transport / Clock / Covariance) với nhãn bằng chứng rõ ràng.
