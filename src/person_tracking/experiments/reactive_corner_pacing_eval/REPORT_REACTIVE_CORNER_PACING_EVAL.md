# Báo cáo Kiểm chứng Cơ chế Giảm tốc Qua cua (Corner Pacing) cho Phương pháp Không Dự báo `RX_B40_KP050_TM15`

## 1. Mục tiêu, Bảo toàn Dữ liệu và Cấu hình Nền (`CONFIRMED`)
- **Trạng thái Backup & Git xác minh:**
  - Nhánh backup `backup/predictive-fov-20261224`, tag `backup-predictive-fov-20261224` và nhánh `master` giữ nguyên tại commit `7a4ddf77853810e998fe0a6cb5870cbdf7978e22`.
  - Git bundle độc lập `/home/thuytran/Backups/ws-predictive-fov-20261224.bundle` đã xác minh `git bundle verify` = **`okay`**.
  - Đang làm việc trên nhánh `experiment/reactive-fov-deadband`; **`0` file mã sản phẩm bị sửa**, toàn bộ kết quả của `reactive_fov_deadband_eval/` và 3 đợt khảo sát dự báo trước được giữ nguyên vẹn, chưa xóa mã dự báo, chưa commit và chưa push.
- **Cấu hình không dự báo nền cố định (`RX_B40_KP050_TM15`):** `predictive_fov_enabled = False`, quy luật vùng chết liên tục, `deadband_offset = 0.40`, `trim_kp = 0.50`, `trim_angular_max = 0.15 rad/s`, `near_edge_threshold = 0.70`, `near_edge_linear_scale = 0.50`, giới hạn robot thật (`0.30 m/s, 0.20 m/s, 0.20 rad/s, allow_lateral_y = True`), `camera_x = +0.20 m`, `HFOV = 60°`, `20 Hz`, `ROS_DOMAIN_ID = 42`.
- **Mục tiêu:** Giải quyết 3 kịch bản thất bại do khuất tường góc trong khi hành khách đi chậm qua cua (`C08`, `C10`, `H03`) bằng cơ chế giảm tốc qua cua thuần túy (không dùng dự báo quỹ đạo, không ước lượng vận tốc tương lai, không tập ứng viên, không hàm chi phí) và kiểm chứng không làm xấu các kịch bản đang thành công.

---

## 2. Phân tích Cơ chế Corner Pacing Hiện có và Trace `C08 / C10 / H03` (`CONFIRMED`)

### 2.1. Logic hiện tại trong `velocity_guard.py:757-777`
```python
if self.limits.predictive_fov_enabled and (abs(angular_z_in) > 0.05 or abs(offset) > 0.35 or near_edge):
    ...
    if abs(angular_z_in) > 0.10 and float(dist) > 1.65:
        turn_pace = max(0.25, 1.0 - (float(dist) - 1.65) / 0.60)
        v_turn_cap = min(v_turn_cap, self.limits.max_linear_x * turn_pace)
```
- **Điều kiện kích hoạt:** nằm bên trong khối `if self.limits.predictive_fov_enabled:` vì ban đầu được viết như trần `v_turn_cap` truyền vào `_select_predictive_twist()`. Điều kiện bên trong: `|ω_in| > 0.10 rad/s` **và** `d > 1.65 m`.
- **Công thức giảm tốc tiến:** tuyến tính theo `d` trên đoạn `0.60 m` xuống đáy `0.25` (đạt đáy tại `d = 2.10 m`), áp trần `v_x_allowed = min(v_x_allowed, max_linear_x * turn_pace)`. Có **bước nhảy gián đoạn theo `|ω_in|`** tại `0.10 rad/s` (ví dụ tại `d = 1.90 m`, `v_x` nhảy từ `0.30 → 0.175 m/s` ngay khi `|ω_in|` vượt `0.10`).
- **Tác động lên `v_y` và `ω`:** **Không thay đổi `linear.y` hay `angular.z`**, chỉ hạ trần `linear.x`.
- **Quan hệ với các cơ chế an toàn khác:** áp sau `distance scaling (2.0–2.5 m)` bằng phép `min(...)`, giữ nguyên toàn bộ dừng `2.50 m` / phục hồi `2.20 m`, giảm tốc `near_edge (×0.50)` và dừng xung đột biên `NAV2_EDGE_TURNING_CONFLICT_STOP`. Không cần `curvature preservation` (`|ω_in| > max_angular_z`) hay `pre-corner scan slowdown` (`|ω_in| > 0.25`, hiếm khi kích hoạt dưới MPPI Omni `0.20 rad/s`).

### 2.2. Bằng chứng từ trace `C08`, `C10`, `H03` trước thời điểm khuất tường (`fig04`)
- **`C08` (`rx_b40_orig`):** từ `t = 16.32..20.77 s`, `d = 1.97–2.06 m`, `|ω_nav| = 0.11–0.24 rad/s`, nhưng không có corner pacing nên `gd_vx = 0.24–0.30 m/s` → bỏ xa khách `0.22 m/s` sau góc phải → khuất tường `t = 20.77 s` (`wall = 1.30 s`, `geom = 0.00 s`) → `ABORT`.
- **`H03` (`rx_b40_orig`):** tương tự, `t = 56.23..60.73 s`, `d = 1.87–1.92 m`, `|ω_nav| = 0.12–0.24`, `gd_vx = 0.22–0.30 m/s` → khuất tường `t = 60.73 s` (`wall = 1.25 s`, `geom = 0.00 s`) → `ABORT`.
- **`C10` (`rx_b40_orig` và `pred_new`):** với `rx_b40_orig`, `d = 1.78–1.96 m` khi vào cua trái ra khỏi hốc B1 (`gd_vx = 0.21–0.27 m/s`) → `ABORT` (`wall = 1.25 s`). Với `pred_new`, corner pacing `d > 1.65 m` đã kéo `d` xuống `1.61 m` tại `t = 32.18 s`, nhưng ngay khi `d < 1.65 m` thì corner pacing tắt đột ngột làm `gd_vx` tăng vọt lên `0.30 m/s` ngay đỉnh cua → `ABORT` (`wall = 1.45 s`).

---

## 3. Đối chứng Gazebo Lần đầu A / B / C & Khảo sát Bổ sung Quy luật Liên tục (`CONFIRMED`)

### 3.1. Đối chứng A (`rx_b40_orig`) vs B (`cp_existing`) vs `cp_cont_d150_w05_m30` vs C (`pred_new`) trên `C08, C10, H03` (`gazebo_abc_c08_c10_h03.csv`)

| Kịch bản | Phương pháp | Trạng thái | Thời gian (s) | Khuất tường (s) | Mất FOV (s) | Dừng (s) | Thời gian CP bật (s) | `TV(vx)/s` | `TV(ωz)/s` | Triệt tiêu Nav2 (s) | P95 / Max `|e|` |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `C08` (phát triển) | A: `rx_b40_orig` | **ABORT (wall)** | 22.0 | 1.30 | 0.00 | 1.15 | 0.0 | 0.097 | 0.101 | 0.95 | 0.614 / 0.639 |
| `C08` (phát triển) | B: `cp_existing` | **SUCCEEDED** | 85.7 | **0.14** | 0.00 | **0.20** | 10.4 | 0.059 | 0.076 | 0.05 | 0.510 / 0.601 |
| `C08` (phát triển) | **B+: `cp_cont_d150_w05_m30`** ★ | **SUCCEEDED** | 85.7 | **0.00** | 0.00 | **0.20** | 12.6 | **0.056** | **0.071** | **0.00** | 0.527 / **0.582** |
| `C08` (phát triển) | C: `pred_new` | SUCCEEDED | 85.7 | 0.85 | 0.00 | 1.15 | — | 0.055 | 0.123 | 1.45 | 0.665 / 0.860 |
| `C10` (phát triển) | A: `rx_b40_orig` | **ABORT (wall)** | 33.5 | 1.25 | 0.00 | 1.05 | 0.0 | 0.090 | 0.104 | 6.65 | 0.564 / 0.605 |
| `C10` (phát triển) | B: `cp_existing` | **SUCCEEDED** | 109.7 | **0.05** | 0.00 | **0.15** | 13.1 | 0.079 | **0.080** | 7.50 | 0.526 / 0.602 |
| `C10` (phát triển) | **B+: `cp_cont_d150_w05_m30`** ★ | **SUCCEEDED** | 109.7 | 0.45 | 0.00 | 0.30 | 18.7 | 0.079 | 0.091 | **7.00** | 0.529 / **0.594** |
| `C10` (phát triển) | C: `pred_new` | **ABORT (wall)** | 34.1 | 1.45 | 0.00 | 1.60 | — | 0.106 | 0.170 | 2.60 | 0.788 / 0.829 |
| `H03` (đối chiếu) | A: `rx_b40_orig` | **ABORT (wall)** | 62.1 | 1.25 | 0.00 | 1.10 | 0.0 | 0.079 | 0.080 | 1.45 | 0.528 / 0.565 |
| `H03` (đối chiếu) | B: `cp_existing` | **SUCCEEDED** | 83.1 | 1.30 | 0.00 | 1.15 | 7.8 | 0.073 | 0.087 | 1.45 | 0.496 / 0.617 |
| `H03` (đối chiếu) | **B+: `cp_cont_d150_w05_m30`** ★ | **SUCCEEDED** | 83.1 | **0.00** | 0.00 | **0.20** | 10.5 | **0.055** | **0.080** | **0.35** | 0.514 / **0.567** |
| `H03` (đối chiếu) | C: `pred_new` | SUCCEEDED | 82.7 | 1.15 | 0.00 | 1.35 | — | 0.064 | 0.157 | 2.80 | 0.669 / 0.816 |

- **Giải đáp câu hỏi trọng tâm Mục 4:** Giảm vận tốc tiến qua cua **thực sự kéo hành khách sát đỉnh cua hơn `0.25–0.35 m`**, triệt tiêu khuất tường mà robot **không bị xoay tại chỗ mất quan sát** (`geom = 0.00 s` ở cả 3 ca). Thậm chí ở `C10`, sự kết hợp giữa trim mượt của `RX_B40` và `corner pacing` giúp cả `cp_existing` và `cp_cont_d150_w05_m30` vượt qua hốc B1 nơi `PRED_NEW` thất bại!

### 3.2. Lý do chọn và đóng băng quy luật liên tục `cp_cont_d150_w05_m30` (`screening_2d_corner_pacing_dev_real.csv`, `fig01`, `fig02`)
Công thức liên tục song tuyến tính (0 bước nhảy vận tốc tại cả ngưỡng khoảng cách lẫn ngưỡng góc quay):
$$f_\omega = \text{clip}\!\left(\frac{|\omega_{\text{in}}| - w_{\text{th}}}{w_{\text{span}}},\,0,\,1\right),\quad f_d = \text{clip}\!\left(\frac{d - d_{\text{start}}}{d_{\text{span}}},\,0,\,1\right),\quad s_{\text{cp}} = 1 - (1 - s_{\min})\,f_\omega f_d$$
với tham số đóng băng: **`d_start = 1.50 m, d_span = 0.50 m, w_th = 0.05 rad/s, w_span = 0.10 rad/s, min_scale = 0.30`**.
- **Trên 2D `DEV_REAL` (29 cấu hình, không phải Gazebo):** giảm `TV(vx)/s` từ `0.1930` (`RX_B40_ORIG`) và `0.1641` (`CP_EXISTING`) xuống **`0.1561`** (`-19.1%` / `-4.9%`), `TV(ωz)/s = 0.0678` (`-18.4%`), `0.00 s` mất FOV/khuất tường.
- **Trên 2 ca phát triển Gazebo `C08` và `C10`:** các cấu hình liên tục khởi động trễ hơn (`d_start = 1.65 m` hoặc `w_th = 0.10 rad/s`) bị `SAFETY_ABORT` ở `C10` hoặc `C08` vì ramp góc làm giảm lực hãm tại `|ω| = 0.11–0.16 rad/s`; chỉ `cp_cont_d150_w05_m30` vượt qua sạch cả `C08` (`wall = 0.00 s`) và `C10` (`wall = 0.45 s`), đồng thời xóa bỏ hoàn toàn `1.30 s` khuất tường suýt abort của `cp_existing` trên `H03` (`1.30 s → 0.00 s`)!

---

## 4. Kiểm chứng Đầy đủ trên Gazebo (`C01..C12`, `3-seed C12`, `H01..H04`, và Tập Độc lập Mới `S01..S04`, `CONFIRMED`)

Toàn bộ các lượt chạy trên `airport_22_10_c7.sdf` + Nav2 MPPI Omni (`ROS_DOMAIN_ID = 42`), `RTF = 1.00`, `collision_monitor` là publisher duy nhất trên `/cmd_vel`, **`0` va chạm, `0` vi phạm vận tốc, `0` chu kỳ tính `> 50 ms`**.

| Bộ kịch bản Gazebo & Phương pháp | Hoàn thành | Ca thất bại | Khuất tường tổng (s) | Mất FOV (`geom`) | Dừng TB (s) | Thời gian chung (s) | `TV(vx)/s` | `TV(ωz)/s` | Triệt tiêu / Đảo chiều Nav2 (s) | Yaw Dev (rad/s) | P95 / Max `|e|` |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **12 chuẩn (`C01..C12`):** `PRED_OFF` | `83.3%` (10/12) | `C03, C11` (TIME) | `1.00` | `0.00` | `1.53` | `57.32` | `0.047` | `0.126` | `14.70 / 5.66` | `0.0314` | `0.228 / 0.657` |
| **12 chuẩn:** `PRED_LEGACY` | `91.7%` (11/12) | `C10` (wall) | `4.30` | `0.00` | `0.75` | `57.83` | `0.059` | `0.178` | `1.70 / 0.69` | `0.0157` | `0.593 / 0.907` |
| **12 chuẩn:** `PRED_NEW` `(15/50/35)` | `91.7%` (11/12) | `C10` (wall) | `3.50` | `0.00` | `0.65` | `57.48` | `0.060` | `0.170` | `2.17 / 0.70` | `0.0153` | `0.592 / 0.945` |
| **12 chuẩn:** `RX_B40_ORIG` | `83.3%` (10/12) | `C08, C10` (wall) | `3.35` | `0.00` | `0.50` | **`56.24`** | **`0.042`** | `0.099` | **`1.23 / 0.42`** | `0.0116` | `0.455 / 0.714` |
| **12 chuẩn:** **`RX_B40+CP_CONT`** ★ | **`100.0%`** (**12/12**) | **Không** | **`1.45`** | `0.00` | **`0.53`** | `58.05` | `0.059` | **`0.096`** | `1.62 / 0.54` | **`0.0092`** | **`0.456`** `/ 0.825` |
| **3-seed `C12`:** `PRED_NEW` | `3/3` | Không | `0.00` | `0.00` | `2.35` | `44.74` | `0.298` | `0.375` | `2.67 / 0.75` | `0.0238` | `0.778 / 0.945` |
| **3-seed `C12`:** `RX_B40_ORIG` | `3/3` | Không | `0.00` | `0.00` | **`1.68`** | **`42.35`** | **`0.208`** | **`0.224`** | **`2.42`** `/ 0.85` | **`0.0106`** | **`0.482`** `/ 0.584` |
| **3-seed `C12`:** **`RX_B40+CP_CONT`** ★ | **`3/3`** | **Không** | `0.00` | `0.00` | `2.12` | `44.52` | `0.290` | `0.231` | `2.72 / 0.83` | `0.0129` | `0.493 /` **`0.555`** |
| **Đối chiếu `H01..H04`:** `PRED_NEW` | `100.0%` (4/4) | Không | `1.15` | `0.00` | `1.29` | `63.88` | `0.117` | `0.205` | `2.21 / 0.82` | `0.0176` | `0.567 / 0.939` |
| **Đối chiếu `H01..H04`:** `RX_B40_ORIG` | `75.0%` (3/4) | `H03` (wall) | `1.25` | `0.00` | `1.38` | **`61.68`** | `0.099` | **`0.099`** | `0.86 /` **`0.00`** | `0.0092` | **`0.462 / 0.660`** |
| **Đối chiếu `H01..H04`:** **`RX_B40+CP_CONT`** ★ | **`100.0%`** (**4/4**) | **Không** | **`0.00`** | `0.00` | **`0.69`** | `63.87` | **`0.098`** | `0.101` | **`0.71`** `/ 0.24` | **`0.0075`** | `0.469 / 0.670` |
| **Độc lập mới `S01..S04`:** `RX_B40_ORIG` | `50.0%` (2/4) | `S01, S02` (wall) | `2.56` | `0.00` | `0.64` | **`55.26`** | `0.069` | `0.098` | `0.71 /` **`0.01`** | `0.0119` | `0.493 / 0.613` |
| **Độc lập mới `S01..S04`:** `CP_EXISTING` | **`100.0%`** (**4/4**) | **Không** | **`0.00`** | `0.00` | **`0.20`** | `55.62` | `0.061` | **`0.085`** | `0.39 / 0.19` | `0.0084` | **`0.469`** `/ 0.641` |
| **Độc lập mới `S01..S04`:** **`RX_B40+CP_CONT`** ★ | **`100.0%`** (**4/4**) | **Không** | **`0.00`** | `0.00` | **`0.20`** | `55.67` | **`0.059`** | **`0.085`** | **`0.17 / 0.04`** | **`0.0067`** | `0.487 /` **`0.607`** |
| **Độc lập mới `S01..S04`:** `PRED_NEW` | **`100.0%`** (**4/4**) | **Không** | **`0.00`** | `0.00` | **`0.20`** | `55.36` | `0.079` | `0.133` | `1.14 / 0.42` | `0.0105` | `0.693 / 0.873` |

- **Đánh đổi đo được rõ ràng (báo cáo trung thực, Mục 7):**
  - So với `RX_B40_ORIG` trên các ca vốn đã thành công: `RX_B40+CP_CONT` chậm hơn trung bình **`+1.81 s`** trên 8 ca chung của `C01..C12` (`58.05` vs `56.24 s`, nhiều nhất là `C09` chữ S `+6.4 s` với `max |e|` tăng `0.531 → 0.825`), và `TV(vx)/s` tăng từ `0.042 → 0.059` trên `C01..C12` (`0.208 → 0.290` trên 3-seed `C12` do nhiễu độ sâu `σ = 0.06 m` làm biến thiên hệ số `f_d` quanh `1.50–2.00 m`). Tuy nhiên, mức `TV(vx)/s` này **vẫn thấp hơn `PRED_NEW`** trên cả 4 bộ thử nghiệm (`0.059` vs `0.060`; `0.290` vs `0.298`; `0.098` vs `0.117`; `0.059` vs `0.079`)!

---

## 5. Trả lời trực tiếp 5 Câu hỏi Kết luận (Mục 8)

1. **Corner pacing có giải quyết được cả ba ca thất bại `C08`, `C10`, `H03` không?** **Có (`CONFIRMED`)**: cả `CP_EXISTING` lẫn **`RX_B40+CP_CONT`** đều đạt **`3/3 SUCCEEDED`** trên `C08, C10, H03` (và `4/4` trên 4 ca khách chậm cua trái/phải độc lập mới `S01..S04`, nơi `RX_B40_ORIG` rớt còn `2/4`). Riêng `RX_B40+CP_CONT` đưa thời gian khuất tường của `C08`, `H03` và `S01..S04` về **`0.00 s`** và giảm tổng khuất tường của 12 ca chuẩn xuống `1.45 s` (`-58.6%` so với `PRED_NEW`).
2. **Có làm xấu các kịch bản vốn đang thành công không?** **Không gây thất bại hồi quy nào (`10/10` ca cũ + `3/3` seed `C12` + `3/3` ca `H01, H02, H04` đều `SUCCEEDED`)**, `TV(ωz)/s` thậm chí giảm nhẹ (`0.099 → 0.096`), nhưng có **đánh đổi nhỏ có kiểm soát**: thời gian hoàn thành tăng trung bình `+1.8 s` (`+6.4 s` ở ca chữ S `C09` do khách lắc ngang làm `d` vượt `1.50 m`), và `TV(vx)/s` tăng nhẹ khi cảm biến độ sâu nhiễu mạnh (`C12`: `0.208 → 0.290`, vẫn thấp hơn `PRED_NEW` `0.298`).
3. **Có cần thay đổi thông số corner pacing không?** **Khuyến nghị nâng cấp từ `CP_EXISTING` (`d>1.65, |ω|>0.10`, bước nhảy) sang `CP_CONT (d_start=1.50 m, d_span=0.50 m, w_th=0.05 rad/s, w_span=0.10 rad/s, min_scale=0.30)`.** Tuy `CP_EXISTING` đã giải được `C08, C10, H03, S01..S04`, nhưng nó có bước nhảy vận tốc tại `|ω|=0.10` và còn `1.30 s` khuất tường sát ngưỡng abort ở `H03`; bản liên tục xóa bỏ bước nhảy, đưa khuất tường `H03` từ `1.30 s → 0.00 s` và đạt `TV(vx)`, `can`, `yd` tốt nhất trên tập độc lập `S01..S04`.
4. **Phương pháp không dự báo (`RX_B40_KP050_TM15 + CP_CONT`) có đủ tốt để thay thế phương pháp dự báo không?** **Có — trên toàn bộ 20 kịch bản Gazebo (`C01..C12`, `H01..H04`, `S01..S04`) và 3-seed `C12`, phương pháp không dự báo đã vượt trội toàn diện so với `PRED_NEW`:**
   - Tỷ lệ hoàn thành: **`20/20 (100.0%)`** vs `19/20 (95.0%)` của `PRED_NEW` (`12/12` vs `11/12` ở tập chuẩn);
   - Tổng khuất tường: **`1.45 s`** vs `4.65 s` của `PRED_NEW` (`-68.8%`); `0.00 s` mất FOV hình học;
   - Dao động góc `TV(ωz)/s`: thấp hơn **`36%–51%`**; `TV(vx)/s`: thấp hơn trên cả 4 bộ;
   - Bám góc Nav2 & xung đột: `Yaw Dev` thấp nhất (`0.0067–0.0092` vs `0.0105–0.0176 rad/s`), triệt tiêu Nav2 ít hơn;
   - Biên an toàn FOV: `P95 |e| = 0.456–0.487` vs `0.567–0.693`; `Max |e|` thấp hơn rõ rệt;
   - Tính toán đơn giản, dễ giải thích, không cần mô hình ngoại suy hay tối ưu ứng viên (`~0.02 ms` vs `0.084–0.47 ms`).
   *(Vẫn cần kiểm chứng 1 vòng thực nghiệm trên phần cứng thật trước khi chốt gỡ bỏ vĩnh viễn nhánh dự báo.)*
5. **Những vấn đề nào còn tồn tại?**
   - **Lọc nhiễu độ sâu đầu vào cho `corner pacing`:** khi độ sâu nhiễu mạnh (`C12`, `σ = 0.06 m`), biến thiên tức thời của `d` làm tăng `TV(vx)/s` (`0.208 → 0.290`); một bộ lọc EMA nhẹ (hoặc `d` đã lọc sẵn từ tracker) trên xe thật sẽ giảm hiệu ứng này.
   - **Thời gian qua đường chữ S có lắc ngang (`C09`):** `d_start = 1.50 m` kích hoạt tương đối thường xuyên (`33.1 s`) làm chậm `+6.4 s` và đẩy `Max |e|` lên `0.825` (vẫn an toàn, `0` mất FOV).
   - **Kiểm chứng trên robot thật (`NOT TESTED` trên phần cứng):** chưa thử với Astra S + YOLO Pose CUDA thật, độ trễ trượt bánh mecanum và hành vi người thật qua góc tường.

---

## 6. Danh mục Biểu đồ và Trạng thái Git (`CONFIRMED`)
- **5 cặp biểu đồ PDF vector + PNG trong `figures/`:** `fig01_corner_pacing_laws`, `fig02_2d_cp_screening`, `fig03_gazebo_comprehensive_comparison`, `fig04_timeseries_c08_c10_h03`, `fig05_new_slow_holdout_trajectories`.
- **Trạng thái Git:** nhánh `experiment/reactive-fov-deadband`, `master` nguyên vẹn ở `7a4ddf77853810e998fe0a6cb5870cbdf7978e22`, `0` file mã sản phẩm bị sửa, không ghi đè các thư mục khảo sát trước, chưa commit và chưa push.
