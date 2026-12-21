---
name: regression-testing
description: >-
  Quy trình truy vết phân hệ bị ảnh hưởng từ git diff (blast radius) và chọn bộ kiểm thử hồi quy phù hợp
  theo từng cấp độ (unit/pytest, mô phỏng Gazebo, kiểm thử đứng yên/phần cứng) cho cả ws và ros2_ws.
  Kích hoạt khi người dùng yêu cầu: kiểm tra hồi quy, regression test, kiểm tra xem sửa đổi có làm hỏng
  phần khác không, chọn bộ test cần chạy sau khi sửa code, hoặc kiểm tra trước khi commit.
---

# Skill: Regression Testing (Kiểm thử Hồi quy)

- **Yêu cầu workspace:** Mở `/home/thuytran/ws`; **mở đủ 2 folder** `ws` + `ros2_ws` khi thay đổi chạm giao tiếp firmware <-> ROS 2 (`odom/unfiltered`, `imu/data`, `cmd_vel`, `bringup`, `ekf.yaml`).

## 1. Bước 1 — Truy vết phạm vi ảnh hưởng từ `git diff`
1. Chạy `git -C <ROOT> status --short` và `git -C <ROOT> diff --stat` trên từng repo có thay đổi.
2. Ánh xạ file đã sửa sang phân hệ & consumer bị ảnh hưởng:
   - `ws/src/airport_robot_voice/**` -> NLU, STT/TTS, `nav_command_node`, tích hợp Escort Phase 9 (`test_audio.py`, `test_ros_lifecycle.py`, `test_places_22_10_c7.py`, pytest toàn bộ package).
   - `ws/src/person_tracking/**` -> `passenger_perception`, `escort_tracking_manager`, `escort_velocity_guard`, giao tiếp `/tracking/session_state` & `/tracking/safety_request` với Voice (build chọn lọc vào overlay thống nhất `build/`/`install/` + test theo `TEST_PLAN.md`).
   - `ws/src/linorobot2/linorobot2_bringup/**` hoặc `linorobot2_base/config/ekf.yaml` -> chuỗi micro-ROS -> EKF -> TF `odom -> base_footprint` -> Nav2.
   - `ws/src/linorobot2/linorobot2_navigation/**` -> AMCL, MPPI Omni, costmap, cả `sim:=true` (`turtlebot3_world` + `places_sim.json`) lẫn `sim:=false` (`22_10_c7` + `places.json`).
   - `ros2_ws/src/linorobot2_hardware/**` -> biên dịch `pio run -e esp32s3`, micro-ROS session/topics, EKF input, động học mecanum.

## 2. Bước 2 — Chọn ma trận kiểm thử tối thiểu nhưng đủ bao phủ
- **Tầng 1 (Bắt buộc nếu có code Python/C++/YAML):** Unit tests (`pytest`, kiểm tra cú pháp YAML/launch/JSON, hoặc biên dịch chọn lọc).
- **Tầng 2 (Khi chạm Nav2, Voice-Nav, Tracking-Escort):** Kịch bản mô phỏng Gazebo (`sim:=true`) tương ứng với phân hệ bị ảnh hưởng.
- **Tầng 3 (Khi chạm firmware, bringup, cảm biến thật):** Kiểm thử đứng yên trên phần cứng thật (chỉ chạy khi có thiết bị và được người dùng yêu cầu).

## 3. Xử lý thất bại & Đầu ra chuẩn
- Nếu bất kỳ ca hồi quy nào `FAIL`, không nới lỏng assertion; báo rõ ca lỗi, log tối thiểu và xác định lỗi mới hay lỗi sẵn có.
- Nếu môi trường thiếu container/Gazebo/phần cứng để chạy một tầng, ghi rõ `BLOCKED` hoặc `NOT TESTED` (tuyệt đối không suy diễn thành `PASS`).
- Báo cáo theo ma trận: File đổi -> Phân hệ ảnh hưởng -> Ca test đã chọn -> Kết quả (`PASS`/`FAIL`/`PARTIAL`/`BLOCKED`/`NOT TESTED`).
