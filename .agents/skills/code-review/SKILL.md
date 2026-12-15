---
name: code-review
description: >-
  Quy trình rà soát mã nguồn có phân cấp mức độ nghiêm trọng từ P0 đến P3, kèm bằng chứng file/dòng cụ thể,
  điều kiện kích hoạt lỗi, tác động hệ thống, đề xuất sửa tối thiểu và liệt kê rõ phần chưa kiểm chứng.
  Kích hoạt khi người dùng yêu cầu: review code, review firmware, kiểm tra diff, rà soát PR/commit,
  đánh giá chất lượng code trước khi nạp hoặc trước khi push.
---

# Skill: Code Review (P0–P3)

- **Yêu cầu workspace:** Dùng được trên `/home/thuytran/ws`, `/home/thuytran/ros2_ws`, hoặc cả hai khi review thay đổi xuyên repo.
- **Nguyên tắc:** Chỉ đọc và phân tích (không tự sửa code trừ khi người dùng yêu cầu sửa sau review). Mọi phát hiện phải gắn file/dòng và nhãn bằng chứng (`CONFIRMED`/`PROBABLE`/`UNVERIFIED`).

## 1. Thang ưu tiên mức độ nghiêm trọng
- **P0 (Nghiêm trọng / An toàn):** Nguy cơ hỏng phần cứng, mất dừng an toàn (`fullStop` / `escort_velocity_guard`), sai chiều quay/kinematics, crash hệ thống, rò rỉ bí mật/credential, hoặc hỏng nhánh chính.
- **P1 (Cao / Logic & Tích hợp):** Lỗi return code / partial init (`RCCHECK`), race condition callback cũ-mới, lệch interface/QoS/frame giữa producer và consumer, lệch `ROS_DISTRO` / `use_sim_time`, memory leak hoặc blocking trong vòng 50 Hz.
- **P2 (Trung bình / Bảo trì & Độ bền):** Thiếu xử lý timeout/reconnect, thiếu kiểm tra input biên, cấu hình real/sim dễ nhầm lẫn, thiếu test cho nhánh lỗi.
- **P3 (Thấp / Gợi ý cải thiện):** Đặt tên, cấu trúc gọn hơn, tài liệu/comment chưa đồng bộ.

## 2. Quy trình rà soát
1. Xác định phạm vi review (`git diff`, danh sách file, hoặc một phân hệ cụ thể như `firmware.ino` + `esp32s3_config.h`).
2. Đọc code thực tế cùng **consumer/caller** liên quan (không review cô lập từng dòng).
3. Kiểm tra theo 6 trục:
   - An toàn phần cứng & dừng khẩn cấp.
   - Return code, partial init, cleanup, reconnect.
   - Đồng hồ (`ROS Clock` vs `monotonic`), timing, blocking, race condition.
   - Hợp đồng giao tiếp (topic, action, QoS, frame, real/sim).
   - Bảo mật (không lọt secret/token/path nhạy cảm).
   - Phạm vi thay đổi (không làm ảnh hưởng thay đổi sẵn có của người dùng).

## 3. Đầu ra chuẩn
- Trình bày theo mẫu `.agents/templates/plan-and-review-template.md` (phần Code Review):
  - Tóm tắt phạm vi & `HEAD`/diff đã đọc.
  - Danh sách phát hiện sắp theo `P0 -> P3`, mỗi mục ghi đủ: **[Mức độ] [Nhãn bằng chứng] File:Dòng -> Điều kiện lỗi -> Tác động -> Đề xuất sửa tối thiểu**.
  - Mục riêng **Phần chưa kiểm chứng (`UNVERIFIED` / `NOT TESTED`)** (ví dụ chưa biên dịch hoặc chưa chạy trên mạch thật).
