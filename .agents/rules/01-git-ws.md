---
trigger: always_on
description: Quy tắc Git bắt buộc và an toàn cho repository ws (/home/thuytran/ws)
---

# Quy tắc Git — Repository `ws`

- **Đường dẫn gốc:** `/home/thuytran/ws`
- **Remote hợp lệ:** `origin` -> `https://github.com/thuytran05/ws.git` (hoặc SSH tương ứng cùng chủ sở hữu/tên repo). Không tự đổi remote, không đổi tên folder/repo.
- **Nhánh mặc định:** `master`. Luôn chạy mọi lệnh Git với `git -C /home/thuytran/ws ...`.

## Trước khi commit hoặc push
1. Kiểm tra `rev-parse --show-toplevel`, `status --short --branch`, `branch -vv`, `remote get-url --all <remote>`, `remote get-url --push --all <remote>` và các override (`branch.*.pushRemote`, `remote.pushDefault`, `remote.*.push`, `mirror`, `insteadOf`). Đảm bảo chỉ có **đúng một đích push khớp**.
2. Xem `git diff` và chạy test phù hợp cho phạm vi thay đổi của riêng `ws`.
3. Không bao giờ in token, URL chứa credentials, email cá nhân hoặc nội dung khóa bí mật.

## Stage và Commit
- Chỉ stage đúng đường dẫn hoặc hunk thuộc nhiệm vụ bằng `git add <path>` hoặc `git add -p`. **Cấm dùng `git add .` hoặc `git add -A`.**
- Bảo toàn tuyệt đối phần đã staged sẵn hoặc thay đổi chưa commit của người dùng; không gộp chúng vào commit khác. Nếu không tách sạch được, dừng phần commit liên quan và báo rõ.
- Không đưa secret, `build/`, `install/`, `log/`, `.pio/`, binary build, file log thô hay file `.zip` vào Git.
- Cho phép version-control `.agents/` (Rules, Skills, Context, Templates) của riêng `ws` khi người dùng yêu cầu đẩy phần setup; không tự ý thêm `.agents/` vào `.gitignore`.
- Không dùng `git reset --hard` hoặc `git clean -fd`.

## Push
- Chỉ push khi người dùng **yêu cầu push rõ ràng** (các câu như "setup Git để sau này đẩy riêng" không phải lệnh push).
- Tạo commit độc lập cho `ws`; không sửa repo `ros2_ws` nếu nhiệm vụ chỉ thuộc `ws`.
- Push đúng nhánh đã xác minh bằng refspec tường minh: `git -C /home/thuytran/ws push <remote> HEAD:refs/heads/<nhánh>`.
- **Cấm dùng** `--force`, `--mirror`, `--all`, `--tags`, hoặc `--no-verify` khi push thật.
- Sau khi push, kiểm tra lại SHA trên remote và báo rõ: repo, nhánh, SHA, trạng thái từng bên. Nếu một repo thất bại khi đẩy hai repo, không tự hoàn tác lịch sử repo đã push thành công.
