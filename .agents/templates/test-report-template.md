# Báo cáo Kiểm thử (Test Report)

## 1. Thông tin Phiên kiểm thử
- **Thời gian:** `YYYY-MM-DD HH:MM`
- **Môi trường:** Host Ubuntu 22.04 / Dev Container ROS 2 Jazzy (`ROS_DOMAIN_ID=0`) / PlatformIO `6.2.0`
- **Chế độ:** Mock / Simulation (`sim:=true`, `places_sim.json`) / Real Robot (`sim:=false`, `22_10_c7`, `places.json`)
- **Commit SHA & trạng thái working tree:**
  - `ws`: `<branch>` @ `<sha>` (`clean` / `dirty: ...`)
  - `ros2_ws` (`Mobile-robot`): `<branch>` @ `<sha>` (`clean` / `dirty: ...`)

## 2. Kết quả từng Ca thử

| Mã ca | Mô tả ca thử | Cấp độ | Trước (Baseline) | Sau (After) | Trạng thái (`PASS`/`FAIL`/`PARTIAL`/`BLOCKED`/`NOT TESTED`) |
| --- | --- | --- | --- | --- | --- |
| TC-01 | | Mock / Sim / HW | | | |
| TC-02 | | | | | |

## 3. Số liệu đo chính (nếu có)
- Tần số topic (`Hz`), độ trễ (`ms`), sai số vị trí/góc (`m`/`rad`), tỷ lệ pass unit test (`X/Y`).

## 4. Bằng chứng Log gốc (đã lọc bỏ bí mật)
- Đường dẫn log đầy đủ (nếu lưu ngoài Git):
```text
<trích đoạn log quan trọng>
```

## 5. Giới hạn & Rollback
- **Giới hạn chưa kiểm chứng:**
- **Phương án rollback nếu phát hiện hồi quy:**
