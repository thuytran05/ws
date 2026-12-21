---
trigger: model_decision
description: Áp dụng khi cần chạy lệnh ROS 2, build colcon, kiểm tra Docker Dev Container, PlatformIO hoặc xử lý khác biệt giữa host Ubuntu 22.04 và container ROS 2 Jazzy.
---

# Quy tắc Môi trường Thực thi (`ws`)

- **ROS Distro mục tiêu thống nhất:** Toàn bộ hệ thống robot (bao gồm cả micro-ROS firmware) sử dụng **ROS 2 Jazzy**.
- **Host Ubuntu 22.04:** Có thể có ROS 2 Humble cài sẵn (`/opt/ros/humble`) — nhưng Humble **không phải** distro mục tiêu của project — và có PlatformIO Core (`/home/thuytran/.platformio/penv/bin/pio`). **Không chạy lệnh build/run ROS 2 Jazzy trực tiếp trên host.** Khi có nhiệm vụ build/upload firmware trên host sau này, xác minh `ROS_DISTRO=jazzy` cùng dependency và cache micro-ROS thực tế.
- **Docker Dev Container (ROS 2 Jazzy, Ubuntu 24.04):**
  - Workspace mount: host `/home/thuytran/ws` <-> container `/home/ws`.
  - Biến môi trường chuẩn: `ROS_DOMAIN_ID=0`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (xem `.devcontainer/devcontainer.json`).
  - Overlay chuẩn thống nhất (bao gồm cả `person_tracking`, `airport_robot_voice`, `linorobot2`, `astra_camera`, `sllidar_ros2`, `teleop_pkg`): `source /opt/ros/jazzy/setup.bash` rồi `source /home/ws/install/setup.bash` (không còn dùng `build_tracking/` hay `install_tracking/`).
- **Tương thích với rule cũ `src/.agent/rules/workspace.md`:**
  - Khi đang ở trong terminal của VS Code Dev Container: chạy lệnh ROS 2 trực tiếp.
  - Khi làm việc từ Ubuntu host cho tác vụ tích hợp và được phép dùng Docker: xác minh container đang chạy có mount đúng `/home/thuytran/ws` tại `/home/ws` bằng `docker ps`, sau đó mới dùng `docker exec`. Lưu ý `src/.agent/rules/workspace.md` (áp dụng cho nhánh voice cũ) từng yêu cầu không dùng `docker exec`; không ghi đè hoặc sửa file cũ, cần báo rõ bối cảnh chạy (trong container hay từ host) khi thực thi.
- Chi tiết môi trường xem `.agents/context/02-environment-and-hardware.md`.
