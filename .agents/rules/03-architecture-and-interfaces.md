---
trigger: glob
globs: "src/**"
description: Quy tắc bảo toàn kiến trúc, giao tiếp ROS 2, frame, QoS và phân tách real/sim khi chỉnh sửa mã nguồn trong ws/src.
---

# Quy tắc Kiến trúc và Giao tiếp ROS 2 (`ws/src`)

- **Đọc consumer trước khi đổi interface:** Trước khi thay đổi tên topic, action, schema JSON, QoS, tên frame hoặc launch argument, phải tìm và đọc toàn bộ producer và consumer liên quan (kể cả phía firmware ở `/home/thuytran/ros2_ws` nếu chạm `odom/unfiltered`, `imu/data`, `cmd_vel`).
- **Bảo toàn các hợp đồng cốt lõi:**
  - Frame chuẩn: `map` -> `odom` -> `base_footprint` -> `base_link` -> sensor frames (`ekf.yaml`, `navigation.yaml`).
  - `airport_robot_voice` là chủ sở hữu duy nhất của `NavigateToPose`; `person_tracking` không gửi goal/cancel trực tiếp tới Nav2.
  - Chuỗi vận tốc escort: `Nav2 Smoother -> Escort Velocity Guard -> Collision Monitor -> Base`.
  - Không làm hỏng chế độ `sim:=true` vs robot thật (`sim:=false`), phân biệt `places.json` (`map_id: 22_10_c7`) với `places_sim.json` (`turtlebot3_world`).
- **Tận dụng cấu hình cũ theo đúng đường dẫn (không sao chép):**
  - Khi làm việc với `airport_robot_voice`: đọc `src/.agent/skills/ros2-voice-nav/SKILL.md`, `src/.agent/airport_robot_voice/PROJECT_SPEC.md`, `PROGRESS.md`.
  - Khi làm việc với `person_tracking`: đọc `src/.agent/skills/ros2-person-tracking/SKILL.md`, `src/.agent/person_tracking/WORKFLOW.md`, `INTERFACES.md`, `PROGRESS.md` và tuân thủ allowlist ghi của phân hệ.
- Tham chiếu bảng interface chi tiết tại `.agents/context/03-ros-interfaces-and-real-sim.md`.
