# Checklist Kiểm thử Phần cứng & Mẫu Bàn giao (Hardware Checklist + Handover)

---

## PHẦN A — CHECKLIST KIỂM THỬ PHẦN CỨNG

### 1. Pre-flight (Bắt buộc trước mọi thao tác)
- [ ] Đã có bản backup độc lập (`~/robot_backups/<timestamp>/`) và xác minh checksum.
- [ ] Đã xác nhận đúng cổng thiết bị (ESP32-S3 USB Native `/dev/ttyACM0`, LiDAR, Astra, mic/loa).
- [ ] Đã đóng hoàn toàn `pio device monitor` trước khi chạy `micro_ros_agent` (và ngược lại).
- [ ] Bảo toàn thông số hiệu chỉnh chính thức `#define BATTERY_ADJUST(v) ((v) * ((68 + 20) / 20) / 1020.25)` trong `esp32s3_config.h`.
- [ ] Đối với **debug bringup (Cấp B — Stationary)**: robot đứng yên, **nguồn công suất động cơ được cô lập**, giữ kết nối tín hiệu driver/encoder/IMU, không phát `/cmd_vel`, không calibration động cơ, không chạy Nav2/teleop.
- [ ] Đối với **Cấp C (Upload/Reset) hoặc Cấp D (Motion)**: nguồn/pin ổn định, E-stop sẵn sàng, robot đã **kê bánh lên khỏi mặt đất** trước khi cấp công suất.
- [ ] Người dùng đã xác nhận rõ cấp kiểm thử được phép (không coi nhận diện Skill là quyền tự thao tác): `[ ] A. Static analysis & build` `[ ] B. Stationary hardware testing` `[ ] C. Firmware upload & reset` `[ ] D. Motion testing`.

### 2. Điều kiện dừng khẩn cấp (Abort ngay nếu gặp)
- Bánh quay ngược chiều dự kiến, rung giật mạnh hoặc không dừng khi ngừng `/cmd_vel`.
- Mất kết nối micro-ROS mà robot không `fullStop()`.
- Sụt áp pin bất thường, nóng L298N/motor hoặc có vật cản/người trong vùng di chuyển.

### 3. Cleanup sau thử nghiệm
- [ ] Dừng đúng PID/PGID các tiến trình do phiên thử khởi chạy.
- [ ] Lưu log đã lọc bí mật, không để file rác/binary vào Git.

---

## PHẦN B — BÀN GIAO PHIÊN LÀM VIỆC MỚI (PROJECT HANDOVER)

1. **Mục tiêu & Phạm vi hiện tại:**
2. **Trạng thái Git 2 repo:**
   - `/home/thuytran/ws`: nhánh `<branch>` @ `<sha>`, file modified/untracked: `<...>`
   - `/home/thuytran/ros2_ws`: nhánh `<branch>` @ `<sha>`, file modified/untracked: `<...>`
3. **File đã tạo/sửa trong phiên:**
4. **Quyết định kỹ thuật đã chốt (`CONFIRMED`):**
5. **Giả thuyết & Vấn đề còn mở (`PROBABLE` / `UNVERIFIED` / `REJECTED`):**
6. **Lệnh tái hiện & kiểm chứng tối thiểu (ghi rõ Host vs Dev Container):**
7. **Việc cần làm tiếp theo theo thứ tự ưu tiên:**
8. **Ràng buộc an toàn, backup & Git:** (backup tại `/home/thuytran/robot_backups/...`, không tự flash/chạy motor/push).
