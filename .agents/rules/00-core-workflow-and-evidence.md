---
trigger: always_on
description: Nguyên tắc làm việc, ngữ cảnh Đồ án II Airport Robot và kỷ luật bằng chứng cho workspace ws
---

# Quy tắc Cốt lõi, Ngữ cảnh và Bằng chứng (`ws`)

## 1. Cách làm việc
- Giao tiếp bằng tiếng Việt tự nhiên, ngắn gọn, rõ hành động và kết quả.
- Chủ động kiểm tra thực tế bằng công cụ trước khi kết luận; ưu tiên thay đổi tối thiểu, đúng phạm vi yêu cầu.
- Hỏi xác nhận trước khi thực hiện thao tác vật lý trên robot (cắm/rút dây, nạp flash, chạy motor, đặt pose thật) hoặc khi có quyết định thiết kế chưa đủ căn cứ.
- Không sửa code ứng dụng, cấu hình Docker, thiết lập hệ thống hay cấu hình global nếu nhiệm vụ không yêu cầu.

## 2. Ngữ cảnh Đồ án II — Airport Robot
- Hệ thống gồm 2 repository Git độc lập mở chung trong một project Local:
  - `/home/thuytran/ws` (`thuytran05/ws`, nhánh `master`): ROS 2 Jazzy (bringup, Nav2, SLAM, `airport_robot_voice`, `person_tracking`, UI/công cụ phụ trợ).
  - `/home/thuytran/ros2_ws` (`thuytran05/Mobile-robot`, nhánh `main`): firmware ESP32-S3 Linorobot2 tại `src/linorobot2_hardware/firmware/` và cấu hình tại `src/linorobot2_hardware/config/`.
- Phân biệt rõ **phần tự phát triển** (`airport_robot_voice`, `person_tracking`, cấu hình `esp32s3_config.h`, bản đồ/danh mục địa điểm `22_10_c7` & `places*.json`) với **thành phần nền tảng/có sẵn** (Linorobot2, Nav2, `robot_localization`, SLAM, driver Astra/SL-LiDAR, model Vosk/Piper/Faster-Whisper/YOLO).
- Tài liệu chi tiết nằm tại `.agents/context/` và các cấu hình cũ không sửa đổi nằm tại `src/.agent/` (đặc biệt `src/.agent/rules/workspace.md`, `src/.agent/skills/ros2-voice-nav/SKILL.md`, `src/.agent/skills/ros2-person-tracking/SKILL.md`, cùng `PROJECT_SPEC.md`, `PROGRESS.md`).

## 3. Kỷ luật Bằng chứng và Báo cáo
- Phân tách rõ mức độ chắc chắn của mọi nhận định kỹ thuật:
  - `CONFIRMED`: đã xác minh trực tiếp bằng file/dòng code, lệnh chạy hoặc log thực tế.
  - `PROBABLE`: có dấu hiệu mạnh nhưng chưa loại trừ hết nguyên nhân khác.
  - `UNVERIFIED`: chưa kiểm chứng trong phiên hiện tại.
  - `REJECTED`: đã có bằng chứng bác bỏ.
- Trạng thái kiểm thử chỉ dùng một trong 5 nhãn: `PASS`, `FAIL`, `PARTIAL`, `BLOCKED`, `NOT TESTED`.
- Mọi kết luận hoặc báo cáo kiểm thử phải nêu rõ log/bằng chứng đã lọc bí mật, giới hạn phạm vi và phương án rollback. Tuyệt đối không suy đoán hoặc tạo số liệu giả.
