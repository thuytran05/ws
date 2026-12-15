# Tổng quan Dự án và Kiến trúc Hệ thống — Airport Robot

## 1. Mục tiêu Đồ án II
Xây dựng robot dẫn đường hành khách sân bay (4 bánh mecanum) có khả năng:
1. Tương tác giọng nói tiếng Việt offline (STT, NLU, TTS) để nhận điểm đến, trả lời thông tin và quản lý vòng đời chuyến dẫn đường (`PAUSE`, `RESUME`, `CANCEL`, `REPLACE`, `STATUS`).
2. Nhận diện và theo dõi hành khách phía sau bằng camera RGB-D (Orbbec Astra) nhằm đảm bảo an toàn khi dẫn đường (chỉ di chuyển khi đã khóa hành khách và giữ cổng an toàn vận tốc).
3. Định vị, lập kế hoạch đường đi và điều khiển chuyển động trên nền tảng ROS 2 Jazzy + Nav2 + ESP32-S3 micro-ROS.

## 2. Cấu trúc 2 Repository Độc lập (CONFIRMED)

| Thành phần | Thư mục local | GitHub Remote | Nhánh mặc định | Vai trò chính |
| --- | --- | --- | --- | --- |
| ROS 2 Jazzy Stack | `/home/thuytran/ws` | `https://github.com/thuytran05/ws.git` | `master` | Bringup, EKF, Nav2, SLAM, `airport_robot_voice`, `person_tracking`, driver LiDAR & Astra, micro-ROS Agent |
| Firmware & Hardware | `/home/thuytran/ros2_ws` | `https://github.com/thuytran05/Mobile-robot.git` | `main` | Firmware Linorobot2 ESP32-S3 (`src/linorobot2_hardware/firmware/`), cấu hình phần cứng (`config/custom/esp32s3_config.h`) |

## 3. Phân tách Phần Tự phát triển vs Nền tảng Có sẵn

### Phần tự phát triển / tùy chỉnh của Đồ án II
- **`ws/src/airport_robot_voice`**: NLU tiếng Việt offline, STT (Faster-Whisper mặc định + Vosk dự phòng), TTS (Piper/`paplay` mặc định + eSpeak/log), `nav_command_node` quản lý state machine Nav2 & tích hợp Escort Phase 9, danh mục địa điểm `places.json` (`22_10_c7`) và `places_sim.json`.
- **`ws/src/person_tracking`**: `passenger_perception` (YOLO pose + ByteTrack + depth MAD), `escort_tracking_manager` (khóa phiên, `session_id`, FSM), `escort_velocity_guard` (Active Continuous Zeroing 20 Hz).
- **`ros2_ws/src/linorobot2_hardware/config/custom/esp32s3_config.h`**: Pinout ESP32-S3, L298N, encoder CPR 4 bánh, thông số mecanum, PID, IMU GY-85, hệ số đo áp pin `BATTERY_ADJUST`.
- **Bản đồ thực tế:** `ws/src/linorobot2/linorobot2_navigation/maps/22_10_c7.{pgm,yaml}`.

### Thành phần nền tảng / có sẵn
- **Linorobot2** (`linorobot2_bringup`, `linorobot2_base`, `linorobot2_description`, `linorobot2_navigation`, `linorobot2_gazebo`) & **Linorobot2 Hardware** (`firmware.ino`, `kinematics`, `pid`, `odometry`).
- **ROS 2 Jazzy**, **Nav2** (AMCL, MPPI Omni Controller, Planner, BT Navigator), **`robot_localization`** (EKF), **SLAM Toolbox**.
- **micro-ROS** (`micro_ros_platformio`, `micro-ROS-Agent`).
- **Drivers & AI Models:** `sllidar_ros2`, `ros2_astra_camera`, Faster-Whisper, Vosk, Piper, YOLO pose.

## 4. Luồng Dữ liệu Kiến trúc Tổng thể
1. **Cảm biến & Base (ESP32-S3 -> ROS 2):**
   `ESP32-S3 (micro-ROS 921600 /dev/ttyACM0)` -> `micro_ros_agent` -> `/odom/unfiltered` + `/imu/data` (hoặc `/imu/data_raw` + `/imu/mag`) -> `ekf_filter_node` -> `/odom` + TF `odom -> base_footprint`.
2. **Định vị & Điều hướng:**
   `/scan` (SL-LiDAR) + `/odom` + `map_server` (`22_10_c7` hoặc `turtlebot3_world`) -> `amcl` (TF `map -> odom`) -> Nav2 (`ComputePathToPose`, `NavigateToPose`).
3. **Tích hợp Voice & Person Tracking (Escort Mode):**
   - `airport_robot_voice` là **chủ sở hữu duy nhất** của `NavigateToPose`.
   - `escort_tracking_manager` xuất `/tracking/session_state` và `/tracking/safety_request` (`ABORT`).
   - Chuỗi vận tốc: `Nav2 Smoother -> Escort Velocity Guard -> Collision Monitor -> /cmd_vel -> ESP32-S3`.
