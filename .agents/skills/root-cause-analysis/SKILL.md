---
name: root-cause-analysis
description: >-
  Quy trình phân tích nguyên nhân gốc có kỷ luật: tách triệu chứng khỏi nguyên nhân, lập danh sách giả thuyết,
  xác định điều kiện tái hiện tối thiểu, thử nghiệm A/B từng biến một, ghi nhận bằng chứng bác bỏ và tiêu chí kết luận.
  Kích hoạt khi người dùng mô tả lỗi phức tạp, lỗi chập chờn, lỗi xuyên nhiều tầng (firmware/micro-ROS/EKF/Nav2/Voice/Tracking),
  hoặc yêu cầu điều tra nguyên nhân gốc (RCA, root cause, tại sao lỗi, truy tìm nguyên nhân).
---

# Skill: Root Cause Analysis (Phân tích Nguyên nhân Gốc)

- **Yêu cầu workspace:** Mở `/home/thuytran/ws`; **khuyến nghị mở đủ 2 folder** `ws` + `ros2_ws` khi lỗi có khả năng liên quan tới firmware, micro-ROS, IMU, odometry hoặc động cơ.
- **Nguyên tắc:** Không nhảy thẳng vào sửa code khi chưa có bằng chứng xác nhận nguyên nhân. Không biến giả thuyết thành kết luận.

## 1. Đầu vào cần thu thập
- Mô tả triệu chứng quan sát được (kèm log, tần suất xảy ra, thời điểm bắt đầu).
- Môi trường xảy ra lỗi: Mock / Gazebo (`sim:=true`) / Robot thật (`sim:=false`).
- Thay đổi gần nhất (`git status`, `git diff`, `git log -n 5` ở các repo liên quan).

## 2. Quy trình phân tích
1. **Tách Triệu chứng (Symptom) vs Giả thuyết (Hypothesis):**
   - Liệt kê các sự kiện đo được (`CONFIRMED`), tách riêng khỏi phỏng đoán.
2. **Xác định điều kiện tái hiện tối thiểu (Minimal Reproduction):**
   - Ghi rõ lệnh chạy, tham số, dữ liệu đầu vào và trạng thái trước/sau để tái hiện ổn định.
3. **Liệt kê giả thuyết cạnh tranh (ít nhất 2–3 hướng khi lỗi mơ hồ):**
   - Sắp xếp theo xác suất và chi phí kiểm chứng (kiểm tra chỉ đọc / chi phí thấp trước).
4. **Thiết kế phép thử A/B từng biến một (One Variable at a Time):**
   - Mỗi phép thử chỉ đổi **1 biến**, nêu rõ trước: "Nếu giả thuyết H1 đúng thì đo được X; nếu sai thì bác bỏ H1 (`REJECTED`)".
5. **Thu thập bằng chứng xác nhận hoặc bác bỏ:**
   - Lưu log/chỉ số đo thực tế. Nếu phép thử bác bỏ giả thuyết, gắn nhãn `REJECTED` thay vì xóa đi để tránh lặp lại sai lầm.
6. **Chốt nguyên nhân gốc (Root Cause):**
   - Chỉ gắn `CONFIRMED` khi có bằng chứng trực tiếp giải thích được cơ chế gây lỗi và (nếu đã sửa) khi khắc phục biến đó thì triệu chứng biến mất có thể tái kiểm chứng.

## 3. Xử lý thất bại
- Nếu không thể tái hiện hoặc thiếu phần cứng/log để phân biệt giữa H1 và H2: dừng ở trạng thái `PROBABLE` / `UNVERIFIED`, nêu rõ phép đo tối thiểu cần thực hiện tiếp theo. Không đoán mò để sửa đại.

## 4. Đầu ra chuẩn
- Trình bày theo mẫu `.agents/templates/bug-and-rca-template.md` gồm: Triệu chứng, Điều kiện tái hiện, Bảng giả thuyết (`CONFIRMED`/`PROBABLE`/`REJECTED`/`UNVERIFIED`), Bằng chứng file/dòng/log, và Đề xuất sửa tối thiểu.
