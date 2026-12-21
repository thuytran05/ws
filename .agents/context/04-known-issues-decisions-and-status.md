# Trạng thái Hiện tại, Quyết định Kiến trúc và Known Issues

## 1. Liên kết Tài liệu Tiến độ Hiện có (Nguồn sự thật theo từng phân hệ)
- **Voice & Nav2:** [airport_robot_voice/PROGRESS.md](file:///home/thuytran/ws/src/.agent/airport_robot_voice/PROGRESS.md) và [PROJECT_SPEC.md](file:///home/thuytran/ws/src/.agent/airport_robot_voice/PROJECT_SPEC.md)
  - Trạng thái ghi nhận trong `PROGRESS.md` (`CONFIRMED` từ tài liệu): đã hoàn thiện đến mục 32 (125/125 pytest, 61/61 NLU, tích hợp Faster-Whisper + Mic 9 + Piper/`paplay` mặc định, Escort Phase 9 Gate đạt 4/4 ca Gazebo, sửa lỗi RViz nhảy điểm khi chọn nhà vệ sinh). Bài nói/nghe trực tiếp phần cứng chờ người dùng xác nhận.
- **Person Tracking:** [person_tracking/PROGRESS.md](file:///home/thuytran/ws/src/.agent/person_tracking/PROGRESS.md), [PROJECT_SPEC.md](file:///home/thuytran/ws/src/.agent/person_tracking/PROJECT_SPEC.md), [INTERFACES.md](file:///home/thuytran/ws/src/.agent/person_tracking/INTERFACES.md)
  - Trạng thái ghi nhận trong `PROGRESS.md` (`CONFIRMED` từ tài liệu): Phase 0–10 đạt `PASS` (Phase 3 `PARTIAL/CODE_READY`), Phase 11 (Robot thật + Astra thật) đang ở `SOFTWARE_READY / HARDWARE_PENDING`.
- **Firmware ESP32-S3 (`ros2_ws`):** Chưa chạy kiểm thử phần cứng trong phiên setup (`NOT TESTED`). Toàn bộ hệ thống (gồm micro-ROS firmware) thống nhất dùng **ROS 2 Jazzy**. Biểu thức `#define BATTERY_ADJUST(v) ((v) * ((68 + 20) / 20) / 1020.25)` trong `esp32s3_config.h` là **thông số hiệu chỉnh chính thức đã được người dùng xác nhận (`CONFIRMED`)** (hiện đang ở trạng thái Git chưa commit — giữ nguyên `1020.25`, không hoàn tác về `1000.0`).

## 2. Quyết định Kiến trúc Đã Chốt (`CONFIRMED`)
1. **Hai repository độc lập:** `/home/thuytran/ws` (`master`) và `/home/thuytran/ros2_ws` (`Mobile-robot`, `main`) không gộp repo, không đổi tên folder/remote.
2. **Độc quyền điều hướng:** Chỉ `airport_robot_voice/nav_command_node` sở hữu `NavigateToPose` và `ComputePathToPose`; `person_tracking` chỉ gửi `/tracking/session_state` và `/tracking/safety_request`.
3. **Độc quyền khóa hành khách:** Chỉ `escort_tracking_manager` sinh `session_id`; `escort_velocity_guard` thực hiện Active Continuous Zeroing 20 Hz độc lập khi mất khách/lỗi.
4. **Workspace ROS 2 thống nhất:** Toàn bộ package (bao gồm `person_tracking` và `airport_robot_voice`) build về `build/`, `install/`, `log/` tiêu chuẩn; dùng `--packages-select <pkg> --symlink-install` để tránh rebuild không cần thiết.
5. **Cấu hình Antigravity mới tại root `.agents/`:** Tận dụng và tham chiếu trực tiếp `ws/src/.agent/` (không sửa, xóa hay sao chép cấu hình cũ).

## 3. Known Issues & Điểm cần Kiểm chứng (Phân tách rõ `CONFIRMED` vs `UNVERIFIED`)

| # | Hạng mục | Nhãn | Mô tả thực tế & Ghi chú kiểm chứng |
| --- | --- | --- | --- |
| 1 | Xác minh `ROS_DISTRO=jazzy` khi build firmware (`platformio.ini:19`) | `UNVERIFIED` (chưa build trong phiên setup; **không phải lỗi đã xác nhận**) | Toàn bộ hệ thống (gồm micro-ROS firmware) dùng **ROS 2 Jazzy** (Humble trên host không phải distro mục tiêu). Không mặc định có distro mismatch; khi build/upload sau này cần xác minh rõ `ROS_DISTRO=jazzy` cùng dependency và cache micro-ROS thực tế. |
| 2 | `RCCHECK` không chặn trong `esp32s3_config.h:292-294` | `CONFIRMED` (cấu hình) / `UNVERIFIED` (tác động runtime) | Khi không bật `USE_SYSLOG`, `RCCHECK` chỉ gọi `flashLED(3)` mà không trả `false`, nên `createEntities()` có thể vẫn trả `true` khi khởi tạo từng phần thất bại. |
| 3 | Topic `imu/data` vs `imu/data_raw` (`firmware.ino:357-361`) & `madgwick:=false` (`bringup.launch.py:91`) | `CONFIRMED` (mã nguồn) / `UNVERIFIED` (runtime hiện tại) | `ekf.yaml` subscribe `imu0: imu/data`. Cần kiểm tra thực tế cờ `USE_FAKE_MAG` trên bản firmware đang nạp có khớp với `madgwick:=false` hay không. |
| 4 | `WDT_TIMEOUT` đang bị comment (`esp32s3_config.h:279`) | `CONFIRMED` (cấu hình) | Watchdog phần mềm chưa bật trong file cấu hình hiện tại. |
| 5 | `controller_server.use_sim_time: true` trong `navigation.yaml:61` | `CONFIRMED` (cấu hình) / `UNVERIFIED` (runtime `sim:=false`) | Cần kiểm tra khi chạy `navigation.launch.py sim:=false` xem `nav2_bringup` có ghi đè tham số này về `false` đúng cho robot thật không. |
| 6 | Initial pose thủ công trên bản đồ thật `22_10_c7` | `CONFIRMED` | `amcl` trong `navigation.yaml` không bật `set_initial_pose`, còn `navigation.launch.py` mặc định `turtlebot3_world` và `(0.5, 0.0, 0.0)`. Phải đặt initial pose thủ công khi chạy robot thật. |
| 7 | Rule cũ `ws/src/.agent/rules/workspace.md` cấm `docker exec` | `CONFIRMED` | Rule cũ viết cho ngữ cảnh chạy trong VS Code Dev Container. Không sửa/ghi đè rule cũ; cần nêu rõ bối cảnh chạy khi thao tác từ host. |
| 8 | File untracked `ros2_ws/h origin main` và `ws/kiem_tra_bringup.py`, `ws/src/sllidar_ros2/` | `CONFIRMED` | Đã tồn tại trước phiên setup; giữ nguyên không xóa, không tự ý stage/commit. |
