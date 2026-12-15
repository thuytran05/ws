---
name: generate-test-report
description: >-
  Quy trình tổng hợp báo cáo kiểm thử chuẩn bằng chứng: thông tin môi trường, commit SHA của từng repo,
  danh sách ca thử, số liệu đo thực tế, so sánh trước/sau, trích đoạn log gốc đã loại bỏ bí mật và giới hạn kiểm thử.
  Kích hoạt khi người dùng yêu cầu: tạo báo cáo kiểm thử, xuất test report, tổng hợp kết quả test,
  ghi nhận bằng chứng nghiệm thu, hoặc báo cáo trước/sau khi sửa lỗi.
---

# Skill: Generate Test Report (Tạo Báo cáo Kiểm thử)

- **Yêu cầu workspace:** Dùng được trên `/home/thuytran/ws`, `/home/thuytran/ros2_ws` hoặc cả hai.
- **Nguyên tắc:** Tuyệt đối không tạo số liệu giả, không đánh `PASS` cho ca chưa chạy. Mọi log đưa vào báo cáo phải được lọc sạch bí mật (token, mật khẩu, email cá nhân, URL chứa credentials).

## 1. Đầu vào cần thu thập
- Môi trường chạy: Host OS, Docker container (nếu có), `ROS_DISTRO`, `ROS_DOMAIN_ID`, PlatformIO version, chế độ `sim` hay `real`.
- Trạng thái Git: `git rev-parse HEAD`, nhánh, và tóm tắt thay đổi chưa commit (`git status --short`) của từng repo liên quan.
- Nguồn dữ liệu test: kết quả chạy lệnh thực tế (pytest, Gazebo verifier, `ros2 topic hz`, build log, hardware log).

## 2. Quy trình tổng hợp
1. Sử dụng mẫu chuẩn `.agents/templates/test-report-template.md`.
2. Gắn đúng 1 trong 5 trạng thái cho từng ca thử: `PASS`, `FAIL`, `PARTIAL`, `BLOCKED`, `NOT TESTED`.
3. Lập bảng so sánh **Trước / Sau** (Baseline vs After) với đơn vị đo rõ ràng (Hz, ms, m, rad, số ca pass/tổng số).
4. Đính kèm trích đoạn log gốc quan trọng (đã lọc bí mật) hoặc đường dẫn file log thực tế.
5. Ghi rõ **Giới hạn kiểm thử** (phần nào mới chạy mock/sim, phần nào chưa chạy trên phần cứng thật) và **Phương án rollback**.

## 3. Xác minh trước khi xuất
- Kiểm tra lại không có số liệu nào không xuất phát từ lệnh/log thật.
- Kiểm tra không có thông tin nhạy cảm rò rỉ trong trích đoạn log.
- Kiểm tra vị trí lưu file (nếu xuất báo cáo mới, đặt đúng nơi người dùng yêu cầu; không tự commit vào Git).
