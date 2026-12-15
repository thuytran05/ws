---
name: project-audit
description: >-
  Kiểm tra chỉ đọc toàn bộ trạng thái hai workspace ws và ros2_ws (Mobile-robot): Git root, branch, remote,
  Docker container mount, ROS distro, colcon overlay, PlatformIO (pio), quyền thư mục và thiết bị phần cứng nếu có.
  Kích hoạt khi người dùng hỏi: kiểm tra trạng thái dự án, audit project, kiểm tra môi trường, kiểm tra Git hai repo,
  check Docker/pio/ROS distro, hoặc mở đầu phiên làm việc mới cần xác minh hiện trạng.
  Chỉ đọc, không sửa file hay chạy build/flash.
---

# Skill: Project Audit (Chỉ đọc — Yêu cầu mở đủ 2 folder `ws` + `ros2_ws`)

- **Yêu cầu workspace:** **Bắt buộc mở đủ 2 folder** `/home/thuytran/ws` và `/home/thuytran/ros2_ws`.
- **Nguyên tắc:** 100% chỉ đọc (read-only). Không sửa code, không stage/commit, không build, không mở cổng serial, không làm thay đổi trạng thái hệ thống.

## 1. Đầu vào cần xác định
- Phạm vi kiểm tra: toàn bộ hệ thống (mặc định) hay một nhóm cụ thể (Git / Docker / ROS overlay / PlatformIO / thiết bị).

## 2. Quy trình kiểm tra chỉ đọc
1. **Git hai repository độc lập:**
   - Chạy với `git -C /home/thuytran/ws` và `git -C /home/thuytran/ros2_ws`:
     - `rev-parse --show-toplevel`, `rev-parse HEAD`, `status --short --branch`, `branch -vv`, `remote -v` (lọc bỏ credentials nếu có).
     - Kiểm tra override push (`branch.*.pushRemote`, `remote.pushDefault`, `remote.*.push`, `mirror`, `insteadOf`).
2. **Docker & Mount:**
   - Chạy `docker ps -a --format '{{.ID}}\t{{.Names}}\t{{.Image}}\t{{.Status}}\t{{.Mounts}}'`.
   - Xác minh container Dev Container khớp mount `/home/thuytran/ws` -> `/home/ws` và trạng thái (`Up` hay `Exited`).
3. **ROS Distro & Overlay:**
   - Trên host: kiểm tra `/opt/ros/*` (kỳ vọng `humble`, không dùng để chạy ROS Jazzy).
   - Trong container (nếu đang chạy): kiểm tra `ROS_DISTRO` (`jazzy`), `ROS_DOMAIN_ID` (`0`), `install/setup.bash` và `install_tracking/setup.bash`.
4. **PlatformIO (`pio`):**
   - Kiểm tra `/home/thuytran/.platformio/penv/bin/pio --version` và sự tồn tại của `.pio/build/esp32s3/firmware.bin` (phân biệt rõ với flash thật).
5. **Quyền & Thiết bị (chỉ đọc metadata):**
   - Kiểm tra `stat` / `ls -ld` cho hai root và `.agents/`.
   - Nếu người dùng hỏi về thiết bị đang cắm: kiểm tra `ls -l /dev/ttyACM* /dev/ttyUSB* /dev/video*` (không mở cổng).

## 3. Xử lý thất bại
- Nếu Docker daemon không chạy, container đang dừng hoặc không có thiết bị cắm vào: ghi nhận rõ `BLOCKED` / `UNVERIFIED` cho hạng mục đó, tiếp tục kiểm tra các hạng mục còn lại.

## 4. Xác minh & Đầu ra chuẩn
- Xuất bảng tóm tắt trạng thái theo 5 nhóm (Git `ws`, Git `ros2_ws`, Docker/ROS, PlatformIO, Quyền/Thiết bị) kèm nhãn `CONFIRMED`/`UNVERIFIED` và các điểm cần lưu ý (file modified/untracked hiện có).
