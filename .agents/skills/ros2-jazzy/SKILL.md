---
name: ros2-jazzy
description: >-
  Quy trình thao tác, build và chẩn đoán hệ thống ROS 2 Jazzy trong Dev Container (/home/ws):
  colcon build chọn package, source overlay (install vs install_tracking), ros2 doctor, node, topic, service,
  action, lifecycle, QoS, DDS/ROS_DOMAIN_ID, TF và rosbag.
  Kích hoạt khi người dùng nhắc tới: ROS 2, Jazzy, colcon build, source overlay, ros2 topic/node/service/action/lifecycle,
  QoS mismatch, TF tree, ros2 doctor, rosbag, ROS_DOMAIN_ID hoặc lỗi build/chạy package trong ws.
---

# Skill: ROS 2 Jazzy Operations & Diagnostics (`ws`)

- **Phạm vi workspace:** Chuyên biệt cho `/home/thuytran/ws` (mount `/home/ws` trong Dev Container ROS 2 Jazzy).
- **Cảnh báo môi trường:** Ubuntu host cài ROS 2 Humble (`/opt/ros/humble`). **Không chạy lệnh ROS 2 Jazzy trực tiếp trên host.** Trong Dev Container chạy trực tiếp; từ host (nếu được phép) chỉ dùng `docker exec` vào container có mount khớp `/home/thuytran/ws:/home/ws`.

## 1. Đầu vào cần xác định
- Package hoặc node mục tiêu (`airport_robot_voice`, `person_tracking`, `linorobot2_*`, `sllidar_ros2`, `ros2_astra_camera`, `micro_ros_agent`).
- Bối cảnh thực thi: trong terminal Dev Container hay từ host qua `docker exec`.

## 2. Bước kiểm tra chỉ đọc trước khi thao tác
1. Xác minh đúng môi trường ROS 2 Jazzy:
   - `echo $ROS_DISTRO` (phải là `jazzy`), `echo $ROS_DOMAIN_ID` (mặc định `0`), `echo $ROS_AUTOMATIC_DISCOVERY_RANGE`.
2. Xác minh đúng overlay theo phân hệ:
   - Chung (`linorobot2`, `airport_robot_voice`, ...): `source /opt/ros/jazzy/setup.bash && source /home/ws/install/setup.bash`.
   - Riêng `person_tracking` (cô lập): dùng `build_tracking/` và `install_tracking/` theo `src/.agent/skills/ros2-person-tracking/SKILL.md`, **không** chạy `colcon build` trần ở root làm ghi đè artifact phân hệ khác.

## 3. Thao tác chuẩn (khi được yêu cầu)
1. **Build chọn lọc (không build toàn workspace nếu không cần):**
   - Chung: `colcon build --packages-select <pkg> --symlink-install`
   - Riêng `person_tracking`: `colcon build --packages-select person_tracking --build-base build_tracking --install-base install_tracking --symlink-install`
2. **Chẩn đoán đồ thị ROS 2 (chỉ đọc):**
   - Tổng quan: `ros2 doctor --report`
   - Node/Topic/QoS: `ros2 node list`, `ros2 topic list -t`, `ros2 topic info -v <topic>` (kiểm tra `Reliability`, `Durability` — ví dụ `TRANSIENT_LOCAL` vs `VOLATILE`), `ros2 topic hz <topic>`.
   - Service/Action/Lifecycle: `ros2 service list`, `ros2 action list -t`, `ros2 lifecycle get <node>`.
   - TF: `ros2 run tf2_tools view_frames` hoặc `ros2 run tf2_ros tf2_echo <parent> <child>`.
   - Ghi/phát dữ liệu kiểm thử: `ros2 bag record -o <dir_outside_git> <topics...>` (không lưu bag vào Git).

## 4. Xử lý thất bại
- **Không thấy topic/node:** Kiểm tra `ROS_DOMAIN_ID`, `ROS_AUTOMATIC_DISCOVERY_RANGE`, trạng thái `ros2 daemon` (`ros2 daemon status`), và overlay đã source chưa.
- **Không nhận dữ liệu dù có publisher & subscriber:** Chạy `ros2 topic info -v <topic>` để kiểm tra QoS incompatibility.
- **Lỗi build:** Lưu log lỗi từ `log/latest_build/<pkg>/`, kiểm tra thiếu dependency hoặc Python path trước khi sửa `package.xml`/`CMakeLists.txt`/`setup.py`.

## 5. Xác minh & Đầu ra chuẩn
- Ghi rõ môi trường thực thi (container ID / ROS_DISTRO / overlay), lệnh đã chạy, đầu ra chính, trạng thái (`PASS`/`FAIL`/`BLOCKED`) và giới hạn.
