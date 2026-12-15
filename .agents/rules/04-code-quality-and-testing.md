---
trigger: model_decision
description: Áp dụng khi sửa code, debug lỗi, viết test, kiểm tra hồi quy hoặc review diff trong workspace ws.
---

# Chất lượng Code và Quy trình Kiểm thử (`ws`)

## Chất lượng Code
- Kiểm tra đầy đủ return code, exception, timeout và trạng thái khởi tạo từng phần (partial initialization).
- Đảm bảo cleanup tài nguyên khi lỗi/hủy/shutdown, xử lý reconnect và tránh blocking trong callback hoặc vòng lặp điều khiển.
- Phân biệt rõ **ROS Clock** (có thể bị ảnh hưởng bởi `/clock` và `use_sim_time`) với **Steady/Monotonic Clock** (dùng cho watchdog, heartbeat, timeout giao tiếp).
- Cảnh giác race condition giữa callback cũ/muộn và phiên mới (gắn `session_id`, `mission_id`, `goal_attempt_id`, `sequence_num`).
- **Không che lỗi** bằng cách thêm `sleep`/`delay` tùy tiện, nới dung sai kiểm thử vô căn cứ, hoặc tắt log cảnh báo/lỗi.

## Quy trình Kiểm thử
- Thực hiện theo chu trình phù hợp quy mô task: **Tái hiện -> Đo baseline -> Sửa tối thiểu -> Kiểm thử xác nhận -> Kiểm tra hồi quy -> Review diff**.
- Tách bạch rõ 3 cấp độ kiểm thử và ghi nhãn tương ứng:
  1. **Mock / Unit test** (pytest, fixture cô lập).
  2. **Simulation** (Gazebo + Nav2, `sim:=true`, `places_sim.json`).
  3. **Phần cứng thật** (đứng yên trước, có giám sát khi chuyển động, `sim:=false`, `22_10_c7`).
- Sử dụng mẫu báo cáo trong `.agents/templates/` khi lập kế hoạch, RCA, test report hoặc review.
