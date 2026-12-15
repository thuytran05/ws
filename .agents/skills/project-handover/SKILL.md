---
name: project-handover
description: >-
  Quy trình lập gói bàn giao ngữ cảnh chuẩn khi chuyển sang conversation mới hoặc kết thúc phiên làm việc dài:
  tóm tắt task, danh sách file đã sửa/chưa commit, quyết định đã chốt, giả thuyết còn mở, lệnh tái hiện,
  việc còn lại và các ràng buộc an toàn/Git.
  Kích hoạt khi người dùng yêu cầu: bàn giao phiên làm việc, handover, tóm tắt để mở chat mới,
  lưu trạng thái công việc trước khi dừng, hoặc chuyển giao ngữ cảnh cho phiên tiếp theo.
  Yêu cầu mở đủ hai folder ws và ros2_ws.
---

# Skill: Project Handover (Bàn giao Phiên làm việc — Yêu cầu mở đủ 2 folder `ws` + `ros2_ws`)

- **Yêu cầu workspace:** **Khuyến nghị mở đủ 2 folder** `/home/thuytran/ws` và `/home/thuytran/ros2_ws` để kiểm tra chính xác `git status` và `HEAD` của cả hai bên.

## 1. Quy trình thu thập trạng thái thực tế (chỉ đọc)
1. Kiểm tra `git -C /home/thuytran/ws status --short --branch` & `rev-parse HEAD`.
2. Kiểm tra `git -C /home/thuytran/ros2_ws status --short --branch` & `rev-parse HEAD`.
3. Liệt kê các bản backup liên quan gần nhất (ví dụ `/home/thuytran/robot_backups/...`).
4. Đối chiếu tiến độ trong `ws/src/.agent/airport_robot_voice/PROGRESS.md` và `ws/src/.agent/person_tracking/PROGRESS.md` nếu nhiệm vụ thuộc hai phân hệ này.

## 2. Nội dung bắt buộc của bản bàn giao
Sử dụng phần Handover trong mẫu `.agents/templates/hardware-checklist-and-handover-template.md`, đảm bảo đủ 8 mục:
1. **Mục tiêu & Phạm vi task** (đang làm gì, đã xong phần nào).
2. **Trạng thái Git hai repo** (`HEAD`, nhánh, file modified/untracked, phần nào của user phải giữ nguyên).
3. **Danh sách file đã tạo/sửa** kèm mô tả ngắn.
4. **Quyết định kỹ thuật đã chốt** (`CONFIRMED`).
5. **Giả thuyết & Vấn đề còn mở** (gắn rõ `PROBABLE`/`UNVERIFIED`/`REJECTED` để phiên sau không lặp lại phép thử cũ).
6. **Lệnh tái hiện & kiểm chứng tối thiểu** (ghi rõ chạy trên host hay trong Dev Container).
7. **Việc còn lại theo thứ tự ưu tiên** (bước tiếp theo cụ thể).
8. **Ràng buộc an toàn, rollback và Git** (nhắc rõ điểm không được tự ý làm như flash/chạy motor/push).

## 3. Xác minh đầu ra
- Không chứa bí mật/token/email riêng.
- Phiên mới đọc bản bàn giao có thể tiếp tục ngay mà không phải đoán lại bối cảnh.
