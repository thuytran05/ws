# Mẫu Kế hoạch Thay đổi & Code Review (Plan + Review)

---

## PHẦN A — KẾ HOẠCH THAY ĐỔI (IMPLEMENTATION PLAN)

- **Mục tiêu:**
- **Phạm vi repo & nhánh:** `ws` (`master`) / `ros2_ws` (`main`)
- **Ràng buộc an toàn & không sửa:** (file của người dùng giữ nguyên, không đụng vùng cấm)
- **Các file dự kiến thay đổi:**
  1. `<path>` — `<mục đích thay đổi tối thiểu>`
- **Consumer / Interface bị ảnh hưởng đã kiểm tra:**
- **Kế hoạch kiểm thử & hồi quy:** (Mock / Gazebo / Đứng yên / Phần cứng)
- **Phương án rollback:** (đường dẫn backup hoặc bước hoàn tác sạch)

---

## PHẦN B — CODE REVIEW (P0–P3)

- **Phạm vi review:** (`git diff`, commit hoặc danh sách file)
- **Commit baseline:** `ws`: `<sha>` | `ros2_ws`: `<sha>`

### Danh sách Phát hiện

| Mức độ | Nhãn | File : Dòng | Điều kiện kích hoạt lỗi | Tác động | Đề xuất sửa tối thiểu |
| --- | --- | --- | --- | --- | --- |
| `P0` | `CONFIRMED` | | | | |
| `P1` | `PROBABLE` | | | | |
| `P2` | `CONFIRMED` | | | | |
| `P3` | `CONFIRMED` | | | | |

### Phần chưa kiểm chứng (`UNVERIFIED` / `NOT TESTED`)
- Liệt kê rõ các phần chưa build, chưa chạy mô phỏng hoặc chưa thử trên phần cứng thật.
