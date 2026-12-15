---
name: hardware-testing
description: >-
  Quy trình kiểm thử phần cứng robot thật theo 4 cấp độ an toàn: kiểm tra trước thử (pre-flight),
  cấp chỉ đọc (đứng yên), cấp reset/flash và cấp chuyển động có giám sát; kèm điều kiện dừng khẩn cấp,
  thu thập log và cleanup tiến trình.
  Kích hoạt khi người dùng yêu cầu: thử robot thật, test phần cứng, test mạch ESP32/LiDAR/Astra/mic/loa,
  lập checklist kiểm thử phần cứng, nạp firmware và chạy thử, hoặc kiểm tra chuyển động trên xe thật.
  Yêu cầu mở đủ hai folder ws và ros2_ws.
---

# Skill: Hardware Testing (Yêu cầu mở đủ 2 folder `ws` + `ros2_ws`)

- **Yêu cầu workspace:** **Bắt buộc mở đủ 2 folder** `/home/thuytran/ws` và `/home/thuytran/ros2_ws`.
- **Nguyên tắc tối thượng:** **Không coi việc nhận diện Skill là quyền tự động thao tác phần cứng.** Mặc định chỉ dừng ở **Cấp A (Static analysis & build)** và **Cấp B (Stationary hardware testing)** khi được yêu cầu kiểm tra; tuyệt đối không chuyển sang **Cấp C (Firmware upload & reset)** hoặc **Cấp D (Motion testing)** khi chưa có xác nhận rõ ràng từ người dùng.

## 1. Kiểm tra trước khi thử (Pre-flight Checklist)
1. Xác nhận trạng thái Git & bản backup rollback (`~/robot_backups/<timestamp>/`).
2. Xác nhận đúng thiết bị USB trên hệ thống: ESP32-S3 USB Native (`/dev/ttyACM0`), LiDAR, camera Astra, micro/loa.
3. Đảm bảo **không** có tiến trình nào giữ chung cổng serial (tắt hoàn toàn `pio device monitor` trước khi mở `micro_ros_agent`, và ngược lại).
4. Kiểm tra điều kiện vật lý với người dùng:
   - Với **debug bringup (Cấp B — đứng yên):** robot đứng yên, **nguồn công suất động cơ được cô lập**, giữ kết nối tín hiệu driver/encoder/IMU, không phát `/cmd_vel`, không calibration động cơ, không chạy Nav2 hoặc teleop.
   - Với **Cấp C / Cấp D:** pin đủ áp, công tắc nguồn/E-stop trong tầm tay, robot đã kê bánh lên khỏi mặt đất trước khi cấp công suất.

## 2. Phân cấp 4 mức thực thi
- **A. Static analysis và build:** Kiểm tra cấu hình, mã nguồn, biên dịch chọn lọc — không tác động phần cứng.
- **B. Stationary hardware testing:** Chạy `micro_ros_agent` / `bringup.launch.py` / cảm biến ở trạng thái đứng yên (cô lập nguồn công suất động cơ cho debug bringup). **Không phát `/cmd_vel`, không calibration động cơ, không chạy Nav2 hoặc teleop.**
- **C. Firmware upload và reset (Cần xác nhận người dùng):** Đóng Agent -> xác minh `ROS_DISTRO=jazzy` & dependency/cache -> nạp firmware -> mở lại Agent -> xác minh quay về Cấp B đạt chuẩn.
- **D. Motion testing (Cần xác nhận người dùng):**
  - Giai đoạn D1: Kê bánh không chạm đất -> thử lệnh tốc độ nhỏ từng trục (`vx`, `wz`, `vy`).
  - Giai đoạn D2: Hạ bánh trong không gian trống -> thử quãng ngắn, tốc độ thấp, luôn sẵn sàng dừng khẩn cấp.

## 3. Điều kiện dừng ngay lập tức (Abort / Stop Criteria)
- Bánh quay ngược chiều dự kiến, giật mạnh hoặc không dừng sau khi ngừng lệnh `/cmd_vel`.
- Nhiệt độ L298N/motor tăng bất thường, sụt áp pin mạnh hoặc mùi khét.
- Mất kết nối micro-ROS liên tục mà robot không thực hiện `fullStop()`.
- Mất TF `odom -> base_footprint`, `/scan` treo hoặc hành khách/vật cản xuất hiện trong vùng nguy hiểm.

## 4. Thu log & Cleanup sau thử nghiệm
- Lưu log có timestamp (đã lọc bí mật) vào thư mục ngoài Git hoặc đúng thư mục evidence theo quy ước phân hệ.
- Dừng sạch đúng các tiến trình/PID do phiên thử khởi chạy (tránh `pkill` bừa bãi làm chết phiên của người dùng).
- Dùng mẫu `.agents/templates/hardware-checklist-and-handover-template.md` để ghi nhận kết quả.
