# Bảng ROS 2 Interface và Đối chiếu Real vs Simulation

## 1. Bảng ROS 2 Interfaces (Có nguồn xác minh `CONFIRMED`)

### A. Tầng Firmware / Bringup / Localization
> **Lưu ý về Timing:** Trong `firmware.ino`, dòng 79 có `#define CONTROL_TIMER 20`, nhưng timer điều khiển thực tế được khởi tạo tại dòng 415–419 bằng `const unsigned int control_timeout = 20;` và `RCL_MS_TO_NS(control_timeout)`. Luôn phân biệt **chu kỳ cấu hình** với **tần số đo thực tế** và không áp dụng mục tiêu 50 Hz cho mọi topic.

| Interface | Kiểu | Producer -> Consumer | QoS / Chu kỳ cấu hình (dự kiến) | Nguồn |
| --- | --- | --- | --- | --- |
| `/odom/unfiltered` | `nav_msgs/Odometry` | `esp32s3` -> `ekf_filter_node` | Default / dự kiến 50 Hz (`control_timeout = 20` ms) | `firmware.ino:345-350,415-419`, `ekf.yaml:17` |
| `/imu/data` hoặc `/imu/data_raw` + `/imu/mag` | `sensor_msgs/Imu`, `MagneticField` | `esp32s3` -> (`madgwick` nếu có) -> `ekf_filter_node` | Default / dự kiến 50 Hz (phụ thuộc `USE_FAKE_MAG`) | `firmware.ino:352-370,415-419`, `bringup.launch.py:90-117`, `ekf.yaml:24` |
| `/odom` (remap từ `odometry/filtered`) | `nav_msgs/Odometry` | `ekf_filter_node` -> Nav2 / AMCL / Tracking | EKF cấu hình `frequency: 50.0` Hz + TF `odom -> base_footprint` | `bringup.launch.py:85,127`, `ekf.yaml:3-10` |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 -> Velocity Guard -> Collision Monitor -> `esp32s3` | Default | `firmware.ino:408-413`, `INTERFACES.md` |
| `/battery` | `sensor_msgs/BatteryState` | `esp32s3` -> monitoring | `BATTERY_TIMER = 2000` ms, khoảng `0.5 Hz` | `firmware.ino:82,371-379` |
| `/scan` | `sensor_msgs/LaserScan` | LiDAR driver -> AMCL & Costmaps | SensorData | `navigation.yaml:39` |

### B. Tầng Voice & Navigation (`airport_robot_voice`)
| Interface | Kiểu | QoS | Vai trò | Nguồn |
| --- | --- | --- | --- | --- |
| `/voice/text` | `std_msgs/String` | Volatile, Depth 10 | Transcript từ keyboard/mic/WAV | `airport_robot_voice/PROGRESS.md:65` |
| `/voice/intent` | `std_msgs/String` (JSON v1.0) | Volatile, Depth 10 | Ý định & đích đã chuẩn hóa | `airport_robot_voice/PROGRESS.md:66` |
| `/voice/say` | `std_msgs/String` (JSON) | Volatile, Depth 10 | Yêu cầu phát giọng nói (`speech_id`, `mission_id`) | `airport_robot_voice/PROGRESS.md:67` |
| `/voice/speaking` | `std_msgs/Bool` | Volatile, Depth 10 | Trạng thái đang phát âm thanh | `airport_robot_voice/PROGRESS.md:68` |
| `/voice/tts_ack`, `/voice/tts_cancel` | `std_msgs/String` (JSON) | Volatile, Depth 10 | Xác nhận hoàn tất / hủy câu nói TTS | `airport_robot_voice/PROGRESS.md:69-70` |
| `/voice/nav_state`, `/voice/nav_status` | `std_msgs/String` (JSON) | Transient Local, Depth 1 | Trạng thái mission Nav2 & báo cáo 2 pha (5 IDs) | `airport_robot_voice/PROGRESS.md:71,75` |
| `/voice/feedback` | `std_msgs/String` (JSON) | Volatile, Depth 10 | Phản hồi chi tiết theo request | `airport_robot_voice/PROGRESS.md:72` |
| `NavigateToPose`, `ComputePathToPose` | Nav2 Actions | Action | Độc quyền bởi `nav_command_node` | `ros2-voice-nav/SKILL.md:26-28` |

### C. Tầng Person Tracking & Escort (`person_tracking`)
| Interface | Kiểu | QoS | Vai trò | Nguồn |
| --- | --- | --- | --- | --- |
| `/tracking/session_state` | `std_msgs/String` (JSON v1.0) | Transient Local, Depth 1, Reliable (5 Hz + event) | Trạng thái khóa phiên (`session_id`, `locked`, `obs_fresh`, `sequence_num`) | `person_tracking/INTERFACES.md:32-37` |
| `/tracking/safety_request` | `std_msgs/String` (JSON) | Volatile, Depth 10 | Yêu cầu hủy khẩn cấp (`ABORT/STOP`) gửi sang Voice | `airport_robot_voice/PROGRESS.md:74` |

## 2. Đối chiếu Real Robot vs Simulation (CONFIRMED)

| Hạng mục | Robot thật (`sim:=false`) | Mô phỏng Gazebo (`sim:=true`) |
| --- | --- | --- |
| **Bản đồ** | `linorobot2_navigation/maps/22_10_c7.yaml` (`resolution: 0.050`, `origin: [0, 0, 0]`) | `turtlebot3_world` (mặc định trong `navigation.launch.py:26`) |
| **Danh mục địa điểm** | `airport_robot_voice/config/places.json` (`map_id: "22_10_c7"`, `revision: 2`: `info_desk`, `checkin`, `gate_b1`..`b3`, `toilet_1`, tọa độ vùng `x≈48..85, y≈31..48`) | `airport_robot_voice/config/places_sim.json` (16 điểm, gồm `toilet_1`, `toilet_2`, tọa độ vùng `x≈-1..1.8, y≈-1.8..1.8`) |
| **Initial Pose** | **Bắt buộc đặt thủ công** (RViz `2D Pose Estimate` hoặc `/initialpose`) vì `amcl` trong `navigation.yaml` không cấu hình `set_initial_pose: true` và tham số mặc định `navigation.launch.py` là `(0.5, 0.0, 0.0)` (lệch xa hành lang bản đồ `22_10_c7`). | Có thể dùng `initial_pose_x/y/yaw` hoặc kịch bản test tự động trên `turtlebot3_world`. |
| **Đồng hồ (`use_sim_time`)** | `false` (cảnh báo: `controller_server` trong `navigation.yaml:61` đang ghi cứng `use_sim_time: true`, cần kiểm tra giá trị runtime khi chạy thật). | `true` (đồng bộ theo `/clock`; watchdog/heartbeat dùng `monotonic` clock). |
| **Nguồn Odometry/IMU** | ESP32-S3 qua `micro_ros_agent` (`/dev/ttyACM0`, `921600`) + `ekf_filter_node`. | Gazebo plugins. |
