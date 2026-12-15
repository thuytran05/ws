---
name: nav2-navigation
description: >-
  Quy trình kiểm tra và gỡ lỗi ngăn xếp điều hướng Nav2 trên ROS 2 Jazzy: AMCL, lifecycle nodes,
  planner (ComputePathToPose), controller (MPPI Omni), costmap, footprint, NavigateToPose action,
  recovery behaviors, initial pose và phân biệt cấu hình robot thật (22_10_c7) với mô phỏng (turtlebot3_world).
  Kích hoạt khi người dùng nhắc tới: Nav2, AMCL, initial pose, bản đồ 22_10_c7, costmap, footprint,
  MPPI, planner, controller, NavigateToPose, ComputePathToPose, recovery, robot không đi theo đường,
  hoặc chuyển giữa sim và robot thật.
---

# Skill: Nav2 Navigation (`ws`)

- **Phạm vi workspace:** Chuyên biệt cho `/home/thuytran/ws` (`linorobot2_navigation`, `airport_robot_voice`, `person_tracking`).
- **Bảo toàn kiến trúc:** `airport_robot_voice` là chủ sở hữu duy nhất của `NavigateToPose`. Không sửa cấu hình làm hỏng chế độ `sim:=true` khi sửa cho robot thật (`sim:=false`) và ngược lại.

## 1. Cấu hình trọng tâm cần đối chiếu (`CONFIRMED`)
- Launch: `src/linorobot2/linorobot2_navigation/launch/navigation.launch.py`
  - Tham số mặc định: `MAP_NAME='turtlebot3_world'`, `sim:=false`, `rviz:=false`, `initial_pose_x:=0.5`, `initial_pose_y:=0.0`, `initial_pose_yaw:=0.0`.
- Params: `src/linorobot2/linorobot2_navigation/config/navigation.yaml`
  - `amcl`: `robot_model_type: "nav2_amcl::OmniMotionModel"`, `base_frame_id: "base_footprint"`, `odom_frame_id: "odom"`, `global_frame_id: "map"`, `scan_topic: scan`. **Lưu ý:** `navigation.yaml` hiện không đặt `set_initial_pose: true` -> trên robot thật cần đặt **Initial Pose thủ công** (2D Pose Estimate trên RViz hoặc publish `/initialpose`) trước khi điều hướng.
  - `controller_server`: `MPPIController`, `motion_model: "Omni"`, `vx_max: 0.4`, `vx_min: -0.15`, `vy_max: 0.35`, `wz_max: 1.2`, `xy_goal_tolerance: 0.25`, `yaw_goal_tolerance: 0.25`. **Lưu ý:** dòng 61 trong `navigation.yaml` đang có `use_sim_time: true` — kiểm tra kỹ giá trị runtime thực tế khi chạy `sim:=false`.
- Bản đồ & Danh mục địa điểm:
  - Robot thật: `maps/22_10_c7.yaml` (`resolution: 0.050`, `origin: [0, 0, 0]`) + `airport_robot_voice/config/places.json` (`map_id: "22_10_c7"`, gồm `info_desk`, `checkin`, `gate_b1`..`b3`, `toilet_1`).
  - Mô phỏng: `turtlebot3_world` + `airport_robot_voice/config/places_sim.json`.

## 2. Bước kiểm tra chỉ đọc & Chẩn đoán
1. **Lifecycle & Readiness:**
   - Kiểm tra trạng thái các lifecycle node (`map_server`, `amcl`, `planner_server`, `controller_server`, `bt_navigator`, `behavior_server`) đã `active` chưa.
2. **Localization & Initial Pose:**
   - Kiểm tra TF `map -> odom -> base_footprint` tồn tại và không quá hạn (`transform_tolerance: 1.0`).
   - Trên robot thật với bản đồ `22_10_c7`: xác nhận người dùng đã đặt Initial Pose khớp vị trí vật lý của robot và laser scan khớp tường trên bản đồ.
3. **Costmap, Footprint & Planner:**
   - Kiểm tra `global_costmap` / `local_costmap` có nhận `/scan` không; điểm đích trong `places.json` có nằm trong vùng tự do (không dính obstacle/inflation) không.
   - Kiểm tra `ComputePathToPose` có trả đường hợp lệ cho nhóm ứng viên (ví dụ `toilet`).
4. **Controller, Velocity Chain & Recovery:**
   - Khi bật escort (`enable_escort:=true`), nhớ chuỗi vận tốc đi qua `Escort Velocity Guard` -> `Collision Monitor` -> Base; kiểm tra `/tracking/session_state` nếu robot đứng yên dù Nav2 đang chạy.
   - Kiểm tra `progress_checker` và recovery behaviors khi robot bị kẹt.

## 3. Xử lý thất bại & An toàn
- Không gửi goal trên robot thật khi chưa xác minh Initial Pose và không gian vật lý.
- Khi sửa `navigation.yaml`, giữ bản diff nhỏ nhất và chạy kiểm tra đối chiếu trên cả trường hợp `sim:=true` (Gazebo) nếu có thể.

## 4. Đầu ra chuẩn
- Báo cáo rõ chế độ (`sim` hay `real`), bản đồ + file `places*.json` đang dùng, trạng thái lifecycle/TF/AMCL/costmap/action và bằng chứng log.
