# Mẫu Báo cáo Lỗi & Phân tích Nguyên nhân Gốc (Bug + RCA)

## 1. Thông tin chung
- **Tiêu đề lỗi:**
- **Phạm vi repo:** `ws` / `ros2_ws` (`Mobile-robot`) / Cả hai
- **Môi trường:** Mock / Gazebo (`sim:=true`) / Robot thật (`sim:=false`)
- **Commit SHA:** `ws`: `<sha>` | `ros2_ws`: `<sha>`
- **Mức độ nghiêm trọng:** `P0` / `P1` / `P2` / `P3`

## 2. Triệu chứng quan sát được (`CONFIRMED`)
- Mô tả khách quan hành vi thực tế so với kỳ vọng.
- Tần suất xảy ra: Luôn luôn / Chập chờn (`X/Y` lần).
- Trích đoạn log gốc (đã lọc bỏ bí mật):
```text
<dán log ngắn gọn>
```

## 3. Điều kiện tái hiện tối thiểu
1. Môi trường & overlay:
2. Lệnh chạy cụ thể:
3. Đầu vào / thao tác kích hoạt:

## 4. Bảng Giả thuyết và Phép thử A/B

| ID | Giả thuyết | Biến thử nghiệm (A/B) | Kỳ vọng nếu đúng | Bằng chứng thực tế | Kết luận (`CONFIRMED`/`PROBABLE`/`REJECTED`/`UNVERIFIED`) |
| --- | --- | --- | --- | --- | --- |
| H1 | | | | | |
| H2 | | | | | |

## 5. Nguyên nhân gốc & Đề xuất khắc phục tối thiểu
- **Nguyên nhân gốc (`CONFIRMED` / `PROBABLE`):** (kèm file:dòng)
- **Thay đổi đề xuất tối thiểu:**
- **Phương án kiểm chứng & hồi quy:**
- **Phương án rollback:**
