# Báo cáo Khảo sát Bổ sung Hàm Chi phí Dự báo Trường nhìn Hành khách trên Cấu hình Robot Thật (Chương 4 & 5 — Đồ án II)

## 1. Bối cảnh và Phạm vi (`CONFIRMED`)
- **Commit nền:** `148b27b979c024fd6706c6c172ed1ef16584d28f` (`experiment(tracking): khảo sát trọng số hàm chi phí dự báo FOV`).
- **Thư mục khảo sát trước (giữ nguyên, không ghi đè):** `src/person_tracking/experiments/predictive_fov_cost_eval/`.
- **Thư mục khảo sát bổ sung (độc lập):** `src/person_tracking/experiments/predictive_fov_real_profile_eval/`.
- **Cấu hình vận tốc triển khai robot thật (`escort_navigation_real.launch.py`):** $v_{x,\max} = 0.30\text{ m/s}$, $\omega_{\max} = 0.20\text{ rad/s}$, $v_{y,\max} = 0.20\text{ m/s}$, `allow_lateral_y = True`, camera sau tại $+0.20\text{ m}$, HFOV $60^\circ$, tần số $20\text{ Hz}$, horizon $0.8\text{ s}$ (4 bước $0.2/0.4/0.6/0.8\text{ s}$), ngưỡng FOV $0.88/0.95$ (cải thiện $0.015$), vùng mềm $0.55$, giảm tốc khoảng cách $[2.0, 2.5]\text{ m}$, chạy lại $2.2\text{ m}$.
- **Ràng buộc tuân thủ:** Không sửa bất kỳ file mã sản phẩm nào; không áp dụng trọng số mới; không đổi cơ chế an toàn; không tăng giới hạn vận tốc nhân tạo; không phát lệnh chuyển động lên robot thật; ROS 2 / Gazebo chạy trong container với `ROS_DOMAIN_ID=42`.

---

## 2. Chẩn đoán khả năng phân biệt các bộ trọng số trên cấu hình robot thật (`CONFIRMED`)

### 2.1. Thống kê trực tiếp theo chu kỳ điều khiển
| Tập kịch bản (`0.30/0.20/0.20`) | Tổng chu kỳ | Kích hoạt FOV dự báo | Ứng viên sinh (TB/min/max) | Ứng viên hợp lệ (TB/min/max) | Chỉ còn 1 ứng viên | `J3 > 0` (vào vùng mềm) | Khác nhau trên 9 bộ $w$ | `OLD` vs `(0.05,0.65,0.30)` | `OLD` vs `(0.10,0.40,0.50)` | Chu kỳ bằng điểm (tie) |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `TEST` khảo sát trước | 18,776 | 7,457 (39.72%) | 36.84 (8/41) | 35.57 (0/41) | 4 (0.054%) | 2,912 (39.2%) | 2,388 (32.02%) | **0** (0.00%) | **1,192** (15.98%) | 5,047 (67.68%) |
| `DEV_REAL` mới (18 lượt) | 26,011 | 9,616 (36.97%) | 36.34 (8/41) | 35.44 (0/41) | 5 (0.052%) | 3,775 (39.3%) | 3,201 (33.29%) | **0** (0.00%) | **1,599** (16.63%) | 6,292 (65.43%) |

### 2.2. Phân bố độ biến thiên của $J_1, J_2, J_3$ giữa các ứng viên hợp lệ (`DEV_REAL`)
- $\Delta J_1 = \max J_1 - \min J_1$: mean `0.9764`, median `1.0000`, P95 `1.0000`, max `1.0000`.
- $\Delta J_2 = \max J_2 - \min J_2$: mean `0.3294`, median `0.3314`, P95 `0.5000`, max `0.5000`.
- $\Delta J_3 = \max J_3 - \min J_3$: mean `0.1275`, median `0.0000`, P95 `0.5593`, max `0.8180` (có `J3 > 0` ở `39.3%` số chu kỳ đa ứng viên).

### 2.3. Giải thích cơ chế toán học & mã nguồn vì sao các bộ trọng số trước cho kết quả giống hệt nhau
1. **Không phải do thiếu ứng viên hợp lệ:** Trung bình có tới `35.44 / 36.34` ứng viên hợp lệ mỗi chu kỳ; tỷ lệ chu kỳ chỉ còn đúng 1 ứng viên chỉ là `0.052%` (`5 / 9,616`).
2. **Ngưỡng chuyển ứng viên góc $w_3 / w_2$ tỷ lệ nghịch với $\omega_{\max}$ (chứng minh từ `velocity_guard.py:877-945`):**
   - Trong `w_options = [w_nav, 0.5*w_nav, 0.25*w_nav, 0.0, w_assist]`, chuyển từ $\omega_n$ sang $0.5\omega_n$ khi $|\omega_n| = \omega_{\max}$ luôn chịu đúng một lượng phạt chuẩn hóa không đổi $\Delta J_2 = \frac{0.5\omega_{\max}}{2\omega_{\max}} = 0.25$.
   - Trong khi đó, lợi ích giảm độ lệch FOV trên horizon $0.8\text{ s}$ tỷ lệ thuận với góc quay $\Delta\theta = 0.4\omega_{\max} \implies \Delta J_3 \propto \omega_{\max}$.
   - Điều kiện chuyển ứng viên $w_3 \Delta J_3 > w_2 \Delta J_2 \iff \frac{w_3}{w_2} > \frac{\Delta J_2}{\Delta J_3} \propto \frac{1}{\omega_{\max}}$.
   - Đo thực nghiệm trên 1.000 ca offline: phân vị P10 của ngưỡng $w_3/w_2$ tăng từ `0.3577` (`0.40 rad/s`) lên `0.6817` (`0.20 rad/s`); trung vị tăng từ `1.0654` lên `1.5126`.
   - Tại $w_3/w_2 = 0.462$ (`(0.05,0.65,0.30)`), tỷ lệ ca kích hoạt giảm tốc góc ở `0.40 rad/s` là `29.86%`, nhưng rơi xuống chỉ còn `0.62%` ở `0.20 rad/s`. Vì `OLD_EQUIV_REAL` ($w_3/w_2 = 0.300$) và cả 3 ứng viên cũ ($0.444, 0.455, 0.462$) đều nằm **dưới ngưỡng chuyển tiếp `~0.68`**, chúng có **0/9,616 chu kỳ khác biệt** trên `DEV_REAL` và **0/7,457 chu kỳ khác biệt** trên `TEST` cũ.
3. **Ảnh hưởng lớn của thứ tự duyệt khi bằng điểm (`velocity_guard.py:884-891, 943`):**
   - Có tới `6,292/9,616` (`65.43%`) chu kỳ dự báo xảy ra bằng điểm, trong đó `6,285` (`99.89%`) là bằng điểm giữa `(vc, v_y_allowed, wc)` và `(vc, 0.0, wc)` khi $J_3 = 0$ (do cả $J_1$ lẫn $J_2$ không phụ thuộc $v_y$).
   - So sánh chặt `<` (`vy_options = [v_y, 0.0]`) với đảo thứ tự `[0.0, v_y]` (hoặc `<=`): trên `OLD_REAL`, `P95 |e|` đổi từ `0.5885` xuống `0.5497`; trên `W_10_40_50`, `P95 |e|` đổi từ `0.5362` xuống `0.5030` và `TV(ωz)` giảm từ `24.66` xuống `22.85`.

---

## 3. Tách nguyên nhân mất quan sát và chuẩn hóa cách tổng hợp P95 (`CONFIRMED`)

- **5 nguyên nhân độc lập theo từng chu kỳ (`real_eval_core.py`):**
  1. `geom_fov`: $|e| > 1.0$ hoặc $z_{\text{opt}} \le 0$ (ngoài hình nón $60^\circ$ hình học của camera sau).
  2. `depth_range`: $z_{\text{opt}} \le 0.40\text{ m}$ hoặc $z_{\text{opt}} \ge 5.0\text{ m}$ (ngoài vùng đo depth hợp lệ, tách riêng `behind_cam`, `too_close`, `too_far`).
  3. `wall_occ`: tia camera–hành khách bị ô tường trên bản đồ `22_10_c7.pgm`/`corridor_turns.pgm` che khuất.
  4. `frame_drop`: rơi khung hình cảm biến (mô phỏng ngẫu nhiên $2.0\%$ trên `DEV_REAL`, $2.5\%$ trên `TEST_REAL` ở các ca nhiễu).
  5. `invalid_obs`: cờ `depth_valid=False` thoáng qua khi hành khách vẫn thấy hình học ($1.5\%$ ở các ca nhiễu).
- **Xử lý nhiều nguyên nhân đồng thời:** báo cáo đồng thời (a) thống kê *bao hàm* cho từng nguyên nhân và (b) phân rã *loại trừ lẫn nhau* theo từng tổ hợp (`loss_exclusive_combos_total_s`) bảo đảm tổng bằng đúng `total_unobs_time_s`, không đếm trùng. Trên `TEST_REAL`, tổng thời gian mất quan sát trên 18 lượt của `OLD_EQUIV_REAL` gồm `16.20 s` `frame_drop` đơn lẻ + `12.55 s` `invalid_obs` đơn lẻ + `1.65 s` `wall_occ` đơn lẻ (0 s chồng lấn), còn `DEV_BAL` và `DEV_FOV` đưa `wall_occ` về `0.00 s`.
- **Phân biệt ràng buộc FOV dự báo vs FOV hình học thực tế:** ràng buộc dự báo (`0.88` thường / `0.95` phục hồi + cải thiện `0.015`) kiểm tra độ lệch *dự báo* trên 4 mốc $0.2..0.8\text{ s}$ có chừa biên an toàn `12%` trước biên ảnh thật $|e| = 1.0$; nhờ đó trong toàn bộ `DEV_REAL` và `TEST_REAL`, `geom_fov` đều giữ ở `0.000 s` ngay cả khi khách đi sát biên hoặc lắc ngang.
- **Giải thích 3 cách tổng hợp P95:**
  1. `p95_visible_mean_ep` (chỉ tiêu chính): trung bình theo lượt của P95 tính *riêng trên các mẫu thấy được hình học* (không kẹp, phản ánh độ ổn định bám trung tâm khi camera thấy khách).
  2. `p95_visible_pooled`: P95 tính trên toàn bộ mẫu thấy được gộp chung từ 18 lượt (cao hơn `~0.03–0.06` do lượt dài/nhiễu đóng góp nhiều mẫu hơn).
  3. `p95_all_capped2_mean_ep` (đối chiếu khảo sát trước): P95 trên tất cả các mẫu, gán `min(2.0, |e|)` khi mất quan sát. Kèm tỷ lệ mẫu bị kẹp (`capped_sample_ratio`, đạt `~0.000–0.001` trên `TEST_REAL` nên hai giá trị `p95_visible_mean_ep` và `p95_all_capped2_mean_ep` gần trùng nhau).

---

## 4. Bảng kết quả khảo sát 70 cấu hình + `PRED_OFF` trên `DEV_REAL` (`0.30/0.20/0.20`, `CONFIRMED`)

Tập `DEV_REAL` gồm 14 dạng kịch bản / 18 lượt (12 dạng trên bản đồ thật `22_10_c7.pgm`, 2 dạng trên `corridor_turns.pgm`, bao phủ đủ 7 nhóm: rẽ trái/phải, lệch biên, di chuyển ngang, đi chậm gần ngưỡng $2.0–2.5\text{ m}$, rẽ chữ S liên tiếp, đổi vận tốc và nhiễu cảm biến/odom/rơi khung).

| # | Config ID | $w_1$ | $w_2$ | $w_3$ | $w_3/w_2$ | Comp | Wall Occ (s) | P95 $|e|$ vis | Time (s) | Stop (s) | Yaw Dev | TV($\omega_z$)/s | Sw/phút | Pareto |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 1 | `W_00_00_100` | 0.000 | 0.000 | 1.000 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 2 | `W_00_10_90` | 0.000 | 0.100 | 0.900 | 9.0 | 100.0% | 0.000 | 0.5117 | 73.34 | 0.492 | 0.02839 | 0.3073 | 65.6 | Yes |
| 3 | `W_00_20_80` | 0.000 | 0.200 | 0.800 | 4.0 | 100.0% | 0.000 | 0.5157 | 73.30 | 0.492 | 0.02758 | 0.3064 | 64.8 | Yes |
| 4 | `W_00_30_70` | 0.000 | 0.300 | 0.700 | 2.3333 | 100.0% | 0.000 | 0.5241 | 73.16 | 0.489 | 0.02631 | 0.3105 | 67.8 | Yes |
| 5 | `W_00_40_60` | 0.000 | 0.400 | 0.600 | 1.5 | 100.0% | 0.008 | 0.5324 | 73.05 | 0.494 | 0.02466 | 0.3059 | 64.6 | Yes |
| 6 | `W_00_50_50` | 0.000 | 0.500 | 0.500 | 1.0 | 100.0% | 0.011 | 0.5463 | 72.84 | 0.500 | 0.02198 | 0.3033 | 61.0 | Yes |
| 7 | `W_00_60_40` | 0.000 | 0.600 | 0.400 | 0.6667 | 100.0% | 0.128 | 0.5865 | 72.25 | 0.642 | 0.01544 | 0.2612 | 17.7 | Yes |
| 8 | `W_00_70_30` | 0.000 | 0.700 | 0.300 | 0.4286 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 9 | `W_00_80_20` | 0.000 | 0.800 | 0.200 | 0.25 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 10 | `W_00_90_10` | 0.000 | 0.900 | 0.100 | 0.1111 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 11 | `W_00_100_00` | 0.000 | 1.000 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 12 | `W_10_00_90` | 0.100 | 0.000 | 0.900 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 13 | `W_10_10_80` | 0.100 | 0.100 | 0.800 | 8.0 | 100.0% | 0.000 | 0.5127 | 73.35 | 0.492 | 0.02827 | 0.3066 | 65.2 | Yes |
| 14 | `W_10_20_70` | 0.100 | 0.200 | 0.700 | 3.5 | 100.0% | 0.000 | 0.5155 | 73.28 | 0.489 | 0.02747 | 0.3076 | 65.2 | Yes |
| 15 | `W_10_30_60` | 0.100 | 0.300 | 0.600 | 2.0 | 100.0% | 0.003 | 0.5272 | 73.12 | 0.494 | 0.02577 | 0.3103 | 67.8 | Yes |
| 16 | `W_10_40_50` | 0.100 | 0.400 | 0.500 | 1.25 | 100.0% | 0.031 | 0.5362 | 72.95 | 0.517 | 0.02382 | 0.3075 | 64.3 | Yes |
| 17 | `W_10_50_40` | 0.100 | 0.500 | 0.400 | 0.8 | 100.0% | 0.083 | 0.5582 | 72.79 | 0.589 | 0.02039 | 0.2996 | 54.4 | Yes |
| 18 | `W_10_60_30` | 0.100 | 0.600 | 0.300 | 0.5 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 19 | `W_10_70_20` | 0.100 | 0.700 | 0.200 | 0.2857 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 20 | `W_10_80_10` | 0.100 | 0.800 | 0.100 | 0.125 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 21 | `W_10_90_00` | 0.100 | 0.900 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 22 | `W_20_00_80` | 0.200 | 0.000 | 0.800 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 23 | `W_20_10_70` | 0.200 | 0.100 | 0.700 | 7.0 | 100.0% | 0.000 | 0.5132 | 73.34 | 0.492 | 0.02813 | 0.3090 | 66.5 | Yes |
| 24 | `W_20_20_60` | 0.200 | 0.200 | 0.600 | 3.0 | 100.0% | 0.000 | 0.5176 | 73.26 | 0.489 | 0.02708 | 0.3092 | 65.1 | Yes |
| 25 | `W_20_30_50` | 0.200 | 0.300 | 0.500 | 1.6667 | 100.0% | 0.006 | 0.5309 | 73.08 | 0.492 | 0.02504 | 0.3075 | 65.2 | Yes |
| 26 | `W_20_40_40` | 0.200 | 0.400 | 0.400 | 1.0 | 100.0% | 0.011 | 0.5463 | 72.84 | 0.500 | 0.02198 | 0.3033 | 61.0 | Yes |
| 27 | `W_20_50_30` | 0.200 | 0.500 | 0.300 | 0.6 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 28 | `W_20_60_20` | 0.200 | 0.600 | 0.200 | 0.3333 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 29 | `W_20_70_10` | 0.200 | 0.700 | 0.100 | 0.1429 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 30 | `W_20_80_00` | 0.200 | 0.800 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 31 | `W_30_00_70` | 0.300 | 0.000 | 0.700 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 32 | `W_30_10_60` | 0.300 | 0.100 | 0.600 | 6.0 | 100.0% | 0.000 | 0.5136 | 73.34 | 0.492 | 0.02802 | 0.3074 | 66.2 | Yes |
| 33 | `W_30_20_50` | 0.300 | 0.200 | 0.500 | 2.5 | 100.0% | 0.000 | 0.5232 | 73.18 | 0.489 | 0.02649 | 0.3101 | 68.9 | Yes |
| 34 | `W_30_30_40` | 0.300 | 0.300 | 0.400 | 1.3333 | 100.0% | 0.006 | 0.5342 | 72.99 | 0.497 | 0.02418 | 0.3063 | 65.5 | Yes |
| 35 | `W_30_40_30` | 0.300 | 0.400 | 0.300 | 0.75 | 100.0% | 0.100 | 0.5659 | 72.74 | 0.600 | 0.01927 | 0.2952 | 49.3 | Yes |
| 36 | `W_30_50_20` | 0.300 | 0.500 | 0.200 | 0.4 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 37 | `W_30_60_10` | 0.300 | 0.600 | 0.100 | 0.1667 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 38 | `W_30_70_00` | 0.300 | 0.700 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 39 | `W_40_00_60` | 0.400 | 0.000 | 0.600 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 40 | `W_40_10_50` | 0.400 | 0.100 | 0.500 | 5.0 | 100.0% | 0.000 | 0.5140 | 73.32 | 0.492 | 0.02787 | 0.3073 | 65.3 | Yes |
| 41 | `W_40_20_40` | 0.400 | 0.200 | 0.400 | 2.0 | 100.0% | 0.003 | 0.5272 | 73.12 | 0.494 | 0.02577 | 0.3103 | 67.8 | Yes |
| 42 | `W_40_30_30` | 0.400 | 0.300 | 0.300 | 1.0 | 100.0% | 0.011 | 0.5463 | 72.84 | 0.500 | 0.02198 | 0.3033 | 61.0 | Yes |
| 43 | `W_40_40_20` | 0.400 | 0.400 | 0.200 | 0.5 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 44 | `W_40_50_10` | 0.400 | 0.500 | 0.100 | 0.2 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 45 | `W_40_60_00` | 0.400 | 0.600 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 46 | `W_50_00_50` | 0.500 | 0.000 | 0.500 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 47 | `W_50_10_40` | 0.500 | 0.100 | 0.400 | 4.0 | 100.0% | 0.000 | 0.5157 | 73.30 | 0.492 | 0.02758 | 0.3064 | 64.8 | Yes |
| 48 | `W_50_20_30` | 0.500 | 0.200 | 0.300 | 1.5 | 100.0% | 0.008 | 0.5324 | 73.05 | 0.494 | 0.02466 | 0.3059 | 64.6 | Yes |
| 49 | `W_50_30_20` | 0.500 | 0.300 | 0.200 | 0.6667 | 100.0% | 0.128 | 0.5865 | 72.25 | 0.642 | 0.01544 | 0.2612 | 17.7 | Yes |
| 50 | `W_50_40_10` | 0.500 | 0.400 | 0.100 | 0.25 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 51 | `W_50_50_00` | 0.500 | 0.500 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 52 | `W_60_00_40` | 0.600 | 0.000 | 0.400 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 53 | `W_60_10_30` | 0.600 | 0.100 | 0.300 | 3.0 | 100.0% | 0.000 | 0.5176 | 73.26 | 0.489 | 0.02708 | 0.3092 | 65.1 | Yes |
| 54 | `W_60_20_20` | 0.600 | 0.200 | 0.200 | 1.0 | 100.0% | 0.011 | 0.5463 | 72.84 | 0.500 | 0.02198 | 0.3033 | 61.0 | Yes |
| 55 | `W_60_30_10` | 0.600 | 0.300 | 0.100 | 0.3333 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 56 | `W_60_40_00` | 0.600 | 0.400 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 57 | `W_70_00_30` | 0.700 | 0.000 | 0.300 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 58 | `W_70_10_20` | 0.700 | 0.100 | 0.200 | 2.0 | 100.0% | 0.003 | 0.5272 | 73.12 | 0.494 | 0.02577 | 0.3103 | 67.8 | Yes |
| 59 | `W_70_20_10` | 0.700 | 0.200 | 0.100 | 0.5 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 60 | `W_70_30_00` | 0.700 | 0.300 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 61 | `W_80_00_20` | 0.800 | 0.000 | 0.200 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 62 | `W_80_10_10` | 0.800 | 0.100 | 0.100 | 1.0 | 100.0% | 0.011 | 0.5463 | 72.84 | 0.500 | 0.02198 | 0.3033 | 61.0 | Yes |
| 63 | `W_80_20_00` | 0.800 | 0.200 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 64 | `W_90_00_10` | 0.900 | 0.000 | 0.100 | inf | 100.0% | 0.000 | 0.5043 | 73.49 | 0.497 | 0.03004 | 0.3073 | 65.9 | Yes |
| 65 | `W_90_10_00` | 0.900 | 0.100 | 0.000 | 0.0 | 100.0% | 0.064 | 0.6486 | 72.36 | 0.633 | 0.01640 | 0.2608 | 23.3 | Yes |
| 66 | `W_100_00_00` | 1.000 | 0.000 | 0.000 | inf | 100.0% | 0.064 | 0.6480 | 72.40 | 0.622 | 0.01662 | 0.2641 | 25.4 | Yes |
| 67 | `OLD_EQUIV_REAL` | 0.435 | 0.435 | 0.130 | 0.3 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 68 | `CAND_05_65_30` | 0.050 | 0.650 | 0.300 | 0.4615 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 69 | `CAND_20_55_25` | 0.200 | 0.550 | 0.250 | 0.4545 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 70 | `CAND_35_45_20` | 0.350 | 0.450 | 0.200 | 0.4444 | 100.0% | 0.156 | 0.5885 | 72.25 | 0.686 | 0.01526 | 0.2579 | 14.9 | Yes |
| 71 | `PRED_OFF` | 0.000 | 0.000 | 0.000 | inf | 100.0% | 0.000 | 0.5722 | 72.54 | 2.172 | 0.04952 | 0.1819 | 0.0 |  |

---

## 5. Tinh lọc bước `0.05` và Kiểm định phương pháp lựa chọn trọng số (Mục 8, `CONFIRMED`)

Đã chạy bổ sung `61` cấu hình bước `0.05` quanh vùng chuyển tiếp $w_3/w_2 \in [0.40, 2.60]$ và lân cận hàm cũ (tổng `131` cấu hình trên `DEV_REAL`, `100%` an toàn với `0` vi phạm vận tốc/FOV/va chạm, `100%` hoàn thành).

### 5.1. Kiểm tra chỉ tiêu hằng số và méo do chuẩn hóa Min-Max
- **Chỉ tiêu hằng số (`span = 0`):** `['geom_fov_loss_time_s']` (`geom_fov_loss_time_s = 0.0` trên toàn bộ `131` cấu hình `DEV_REAL`). Khi loại tự động khỏi mẫu số Euclidean, chỉ tiêu hằng không gây `NaN` và không làm lệch khoảng cách Utopia.
- **Chỉ tiêu có biên độ tương đối rất nhỏ (`< 2%`):** `['completion_time_s']` (`completion_time_s` chỉ biến thiên `72.25–73.49 s`, tức `1.69%`). Trong chuẩn hóa Min-Max thuần, chênh lệch nhỏ `1.24 s` bị phóng đại thành `[0, 1]` ngang hàng với mức giảm `22%` của `P95 |e|` hay biến thiên `78%` của tần suất chuyển mức ứng viên. Áp dụng sàn tương đối `rel_floor = 5%` khắc phục độ phóng đại này.

### 5.2. Độ nhạy theo 5 hồ sơ ưu tiên chỉ tiêu đánh giá (`DEV_REAL`)
| Hồ sơ ưu tiên | Thắng (`rel_floor=5%`) | Trọng số $(w_1,w_2,w_3)$ | $w_3/w_2$ | P95 $|e|$ | Time (s) | TV($\omega_z$)/s | Sw/phút | Thắng (Min-Max thuần) |
|---|---|---|---:|---:|---:|---:|---:|---|
| `equal` | `R_15_50_35` | `(0.15, 0.50, 0.35)` | 0.700 | 0.5806 | 72.37 | 0.2738 | 30.3 | `R_15_50_35` |
| `fov_safety_first` | `R_25_40_35` | `(0.25, 0.40, 0.35)` | 0.875 | 0.5522 | 72.79 | 0.2999 | 57.2 | `R_25_40_35` |
| `smoothness_first` | `R_15_50_35` | `(0.15, 0.50, 0.35)` | 0.700 | 0.5806 | 72.37 | 0.2738 | 30.3 | `R_15_50_35` |
| `nav_tracking_first` | `R_15_50_35` | `(0.15, 0.50, 0.35)` | 0.700 | 0.5806 | 72.37 | 0.2738 | 30.3 | `R_15_50_35` |
| `balanced_practical` | `R_15_50_35` | `(0.15, 0.50, 0.35)` | 0.700 | 0.5806 | 72.37 | 0.2738 | 30.3 | `R_15_50_35` |

### 5.3. Độ ổn định lân cận $\pm 0.05$ quanh `R_15_50_35` — phát hiện vách chuyển tiếp gắt
| Cấu hình lân cận | $(w_1,w_2,w_3)$ | $w_3/w_2$ | P95 $|e|$ | Time (s) | Yaw Dev | TV($\omega_z$)/s | Sw/phút |
|---|---|---:|---:|---:|---:|---:|---:|
| **`R_15_50_35` (tâm)** | `(0.15, 0.50, 0.35)` | 0.700 | 0.5806 | 72.37 | 0.01648 | 0.2738 | 30.3 |
| `W_10_50_40` | `(0.10, 0.50, 0.40)` | 0.800 | 0.5582 | 72.79 | 0.02039 | 0.2996 | 54.4 |
| `W_20_50_30` | `(0.20, 0.50, 0.30)` | 0.600 | 0.5885 | 72.25 | 0.01526 | 0.2579 | 14.9 |
| `R_10_55_35` | `(0.10, 0.55, 0.35)` | 0.636 | 0.5883 | 72.25 | 0.01526 | 0.2579 | 14.9 |
| `R_15_45_40` | `(0.15, 0.45, 0.40)` | 0.889 | 0.5516 | 72.79 | 0.02115 | 0.3018 | 58.7 |
| `R_15_55_30` | `(0.15, 0.55, 0.30)` | 0.545 | 0.5885 | 72.25 | 0.01526 | 0.2579 | 14.9 |
| `R_20_45_35` | `(0.20, 0.45, 0.35)` | 0.778 | 0.5615 | 72.73 | 0.01992 | 0.2987 | 52.8 |

**Nhận xét trung thực về độ nhạy:** Khác với dải mượt ở `0.50/0.40`, trên cấu hình robot thật `0.30/0.20`, điểm cân bằng `(0.15, 0.50, 0.35)` ($w_3/w_2 = 0.70$) nằm ngay **vách chuyển tiếp gắt** (`fig03b`): dịch `0.05` về phía $w_2$ (`(0.15,0.55,0.30)`, $w_3/w_2=0.545$) rơi ngay về vùng phẳng của hàm cũ (`Sw/phút = 14.9`, `P95 = 0.5885`), còn dịch `0.05` về phía $w_3$ (`(0.15,0.45,0.40)`, $w_3/w_2=0.889$) làm tần suất chuyển mức nhảy gần gấp đôi (`30.3 → 58.7` lần/phút) trong khi `P95` giảm thêm `0.029`.

---

## 6. Đánh giá độc lập trên tập `TEST_REAL` mới (18 lượt, không chỉnh lại trọng số, `CONFIRMED`)

| Cấu hình | $(w_1,w_2,w_3)$ | Comp | Geom FOV (s) | Wall Occ (s) | Drop (s) | Invalid (s) | Tổng mất (s) | P95 vis (ep) | P95 vis (pool) | Time (s) | Stop (s) | Yaw Dev | $\overline{|\Delta v_x|}$ | $\overline{|\Delta \omega_z|}$ | TV($\omega_z$)/s | Sw/phút | Mod (%) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `PRED_OFF` | `N/A` | 100% | 0.000 | 0.000 | 0.906 | 0.703 | 1.608 | 0.5162 | 0.5669 | 72.84 | 1.569 | 0.04538 | 0.02663 | 0.01171 | 0.2339 | 0.0 | 81.4% |
| `LEGACY_DIRECT_REAL` | `(0.43,0.43,0.13)` | 100% | 0.000 | 0.092 | 0.900 | 0.697 | 1.689 | 0.5476 | 0.5960 | 72.78 | 0.844 | 0.01264 | 0.02589 | 0.01326 | 0.2648 | 2.1 | 66.5% |
| `OLD_EQUIV_REAL` | `(0.43,0.43,0.13)` | 100% | 0.000 | 0.092 | 0.900 | 0.697 | 1.689 | 0.5476 | 0.5960 | 72.78 | 0.844 | 0.01264 | 0.02589 | 0.01326 | 0.2648 | 2.1 | 66.5% |
| `CAND_05_65_30` | `(0.05,0.65,0.30)` | 100% | 0.000 | 0.092 | 0.900 | 0.697 | 1.689 | 0.5476 | 0.5960 | 72.78 | 0.844 | 0.01264 | 0.02589 | 0.01326 | 0.2648 | 2.1 | 66.5% |
| `CAND_20_55_25` | `(0.20,0.55,0.25)` | 100% | 0.000 | 0.092 | 0.900 | 0.697 | 1.689 | 0.5476 | 0.5960 | 72.78 | 0.844 | 0.01264 | 0.02589 | 0.01326 | 0.2648 | 2.1 | 66.5% |
| `CAND_35_45_20` | `(0.35,0.45,0.20)` | 100% | 0.000 | 0.092 | 0.900 | 0.697 | 1.689 | 0.5476 | 0.5960 | 72.78 | 0.844 | 0.01264 | 0.02589 | 0.01326 | 0.2648 | 2.1 | 66.5% |
| `DEV_BAL_R_15_50_35` | `(0.15,0.50,0.35)` | 100% | 0.000 | 0.000 | 0.900 | 0.697 | 1.597 | 0.5353 | 0.5996 | 72.84 | 0.789 | 0.01351 | 0.02560 | 0.01373 | 0.2742 | 19.7 | 66.5% |
| `DEV_FOV_R_25_40_35` | `(0.25,0.40,0.35)` | 100% | 0.000 | 0.000 | 0.908 | 0.706 | 1.614 | 0.5112 | 0.5699 | 73.17 | 0.789 | 0.01814 | 0.02549 | 0.01503 | 0.3002 | 44.5 | 65.6% |
| `DEV_SMT_R_15_50_35` | `(0.15,0.50,0.35)` | 100% | 0.000 | 0.000 | 0.900 | 0.697 | 1.597 | 0.5353 | 0.5996 | 72.84 | 0.789 | 0.01351 | 0.02560 | 0.01373 | 0.2742 | 19.7 | 66.5% |
| `ONLY_W1_100_0_0` | `(1.00,0.00,0.00)` | 100% | 0.000 | 0.025 | 0.903 | 0.697 | 1.625 | 0.5876 | 0.6903 | 72.90 | 0.822 | 0.01455 | 0.02557 | 0.01350 | 0.2695 | 12.1 | 62.5% |
| `ONLY_W2_0_100_0` | `(0.00,1.00,0.00)` | 100% | 0.000 | 0.025 | 0.903 | 0.697 | 1.625 | 0.5894 | 0.6880 | 72.89 | 0.822 | 0.01384 | 0.02559 | 0.01337 | 0.2671 | 8.9 | 62.4% |
| `ONLY_W3_0_0_100` | `(0.00,0.00,1.00)` | 100% | 0.000 | 0.000 | 0.919 | 0.722 | 1.642 | 0.4798 | 0.5150 | 73.89 | 0.803 | 0.02748 | 0.02450 | 0.01669 | 0.3334 | 69.4 | 66.1% |
| `NO_W1_0_50_50` | `(0.00,0.50,0.50)` | 100% | 0.000 | 0.000 | 0.908 | 0.706 | 1.614 | 0.5055 | 0.5595 | 73.24 | 0.786 | 0.01927 | 0.02539 | 0.01528 | 0.3052 | 49.9 | 65.3% |
| `NO_W2_50_0_50` | `(0.50,0.00,0.50)` | 100% | 0.000 | 0.000 | 0.919 | 0.722 | 1.642 | 0.4798 | 0.5150 | 73.89 | 0.803 | 0.02748 | 0.02450 | 0.01669 | 0.3334 | 69.4 | 66.1% |
| `NO_W3_50_50_0` | `(0.50,0.50,0.00)` | 100% | 0.000 | 0.025 | 0.903 | 0.697 | 1.625 | 0.5894 | 0.6880 | 72.89 | 0.822 | 0.01384 | 0.02559 | 0.01337 | 0.2671 | 8.9 | 62.4% |

### Định lượng hiện tượng dao động vận tốc (Mục 7)
- Ở các bộ trọng số có $w_3/w_2 \ge 0.70$, tốc độ góc đầu ra chuyển qua lại giữa các mức rời rạc `[w_nav, 0.5*w_nav, 0.25*w_nav, 0.0, w_assist]` khi độ lệch dự báo dao động quanh vùng mềm $0.55$, làm `cand_any_switches_per_min` tăng từ `2.1` (`OLD_EQUIV`) lên `19.7` (`DEV_BAL`), `44.5` (`DEV_FOV`) và `69.4` (`ONLY_W3`), đồng thời `TV(ωz)/s` tăng từ `0.2648` lên `0.2742` (`+3.5%`) và `0.3002` (`+13.4%`).
- Ở `PRED_OFF`, không có chuyển mức rời rạc (`Sw/phút = 0.0`, `TV(ωz)/s = 0.2339`), nhưng `stop_time_s` tăng gần gấp đôi (`1.569 s` vs `0.789 s`) và `mean_yaw_dev` tăng `3.4×` (`0.0454` vs `0.0135 rad/s`) do cơ chế dừng xung đột biên cứng `NAV2_EDGE_TURNING_CONFLICT_STOP` và trim tỷ lệ liên tục.

---

## 7. Đối chứng tích hợp Gazebo + Nav2 MPPI Omni thực tế (`ROS_DOMAIN_ID=42`, `CONFIRMED`)

Chạy trên ngăn xếp Gazebo + Nav2 MPPI Omni (`navigation_guard_omni.yaml`) + `escort_tracking_manager` + `escort_velocity_watchdog` + `collision_monitor` với đúng giới hạn robot thật (`0.30 m/s, 0.20 rad/s, 0.20 m/s, allow_lateral_y=True`), kịch bản hành lang rẽ trái $90^\circ$ (`corridor_turns`, hành khách `0.28 m/s` + lắc ngang `0.22 m`). Hai chế độ `NORM` sử dụng wrapper thí nghiệm độc lập (`experimental_norm_guard_node.py`), **không sửa mã sản phẩm**.

| Chế độ Gazebo MPPI Omni | Trạng thái | Thời gian (s) | Qua góc (s) | Publisher `/cmd_vel` | P95 $|e|$ | Max $|e|$ | Mất quan sát (s) | TV($v_x$)/s | TV($\omega_z$)/s | Compute TB / Max (ms) |
|---|---|---:|---:|---|---:|---:|---:|---:|---:|---:|
| `GZ_PRED_OFF` | **SUCCEEDED** | 36.13 | 22.29 | `collision_monitor` | **0.2435** | **0.2714** | 0.000 | 0.0527 | 0.1021 | 0.014 / 0.030 |
| `GZ_PRED_LEGACY` | **SUCCEEDED** | 37.43 | 24.52 | `collision_monitor` | **0.8015** | **0.8216** | 0.000 | 0.0797 | 0.1791 | 0.080 / 0.227 |
| `GZ_NORM_15_50_35` | **SUCCEEDED** | 37.63 | 24.59 | `collision_monitor` | **0.7502** | **0.8027** | 0.000 | 0.0857 | 0.1761 | 0.110 / 0.264 |
| `GZ_NORM_25_40_35` | **SUCCEEDED** | 37.74 | 24.40 | `collision_monitor` | **0.6434** | **0.6679** | 0.000 | 0.0729 | 0.1856 | 0.112 / 0.707 |

**Nhận định khách quan từ đối chứng Gazebo thực tế:**
1. **Bên trong nhánh dự báo FOV (`PRED_LEGACY` vs `NORM`):** Kết quả Gazebo xác nhận hoàn toàn phân tích ngưỡng chuyển tiếp ở Mục 2: `GZ_PRED_LEGACY` ($w_3/w_2 = 0.30$) để độ lệch trôi lên `P95 |e| = 0.8015`, `Max |e| = 0.8216` (sát ngưỡng cứng `0.88`). `GZ_NORM_15_50_35` giảm `P95 |e|` xuống `0.7502` (`-6.4%`) đồng thời hơi giảm `TV(ωz)/s` (`0.1761` vs `0.1791`). `GZ_NORM_25_40_35` giảm mạnh `P95 |e|` xuống `0.6434` (`-19.7%`) và `Max |e|` xuống `0.6679` (`-18.7%`) với chỉ `+0.31 s` thời gian và `+3.6%` `TV(ωz)/s`.
2. **So với `GZ_PRED_OFF`:** Trên ca rẽ trái hành lang trơn tru không có xung đột sát biên đột ngột, `GZ_PRED_OFF` giữ khách sát tâm nhất (`P95 = 0.2435`) và mượt nhất (`TV(ωz)/s = 0.1021`) vì dùng trim góc tỷ lệ liên tục ngay từ vùng chết `|e| > 0.08`, trong khi nhánh dự báo tắt trim liên tục và chỉ phản ứng rời rạc khi `E > 0.55`. Ngược lại, trong các ca có khách lệch sát biên và xung đột hướng rẽ trên `DEV_REAL`/`TEST_REAL`, `PRED_OFF` chịu thời gian dừng gấp đôi do `NAV2_EDGE_TURNING_CONFLICT_STOP`. Đây là phát hiện giá trị cho Chương 5 (hướng cải tiến tương lai: kết hợp trim liên tục biên độ nhỏ hoặc thêm phạt biến thiên $|\omega - \omega_{\text{prev}}|$).

---

## 8. Danh mục 8 biểu đồ (PDF vector + PNG trong `figures/`)
1. `fig01_differentiability_threshold.{pdf,png}` — Ngưỡng kích hoạt chuyển ứng viên theo $\omega_{\max}$ và phân rã 9.616 chu kỳ dự báo.
2. `fig02_real_simplex_p95_and_switches.{pdf,png}` — Biểu đồ tam giác `P95 |e|` và tần suất chuyển mức ứng viên trên `DEV_REAL`.
3. `fig03_real_pareto_and_cliff.{pdf,png}` — Biên Pareto và đường cong vách chuyển tiếp theo $w_3/w_2$ trên robot thật.
4. `fig04_loss_cause_breakdown.{pdf,png}` — Phân tách 5 nguyên nhân mất quan sát và so sánh 3 cách tổng hợp `P95` trên `TEST_REAL`.
5. `fig05_test_real_comparison.{pdf,png}` — So sánh đa chỉ tiêu các bộ trọng số trên tập độc lập `TEST_REAL`.
6. `fig06_timeseries_offset_dist_2d.{pdf,png}` — Diễn biến độ lệch ngang $|e(t)|$ và khoảng cách $d(t)$ trên 2 ca `TEST_REAL`.
7. `fig07_velocity_oscillation_2d.{pdf,png}` — Vận tốc trước/sau Guard, tổng biến thiên `TV` và CDF bước nhảy $|\Delta\omega_z|$.
8. `fig08_gazebo_mppi_ablation.{pdf,png}` — Đối chứng 4 chế độ trên Gazebo + Nav2 MPPI Omni (`ROS_DOMAIN_ID=42`).

---

## 9. Phân cấp kiểm thử và Kết luận về lựa chọn trọng số cho robot thật

### Phân cấp kết quả kiểm chứng
- **Tính toán offline (1.000 ca, đối chứng ngưỡng $0.20$ vs $0.40\text{ rad/s}$):** `PASS`.
- **Mô phỏng vòng kín 2D trên bản đồ thật `22_10_c7.pgm` & `corridor_turns.pgm` (`DEV_REAL` 131 cấu hình + `TEST_REAL` 15 cấu hình):** `PASS`.
- **Tích hợp ROS 2 + Gazebo + Nav2 MPPI Omni (`ROS_DOMAIN_ID=42`, 4 chế độ, sole `/cmd_vel` = `collision_monitor`):** `PASS`.
- **Phần cứng robot thật (mecanum + Astra S/Pro + YOLO Pose CUDA):** `NOT TESTED`.

### Kết luận trung thực cho Chương 4 & Chương 5
1. **Không nên dùng trực tiếp bộ `(0.05, 0.65, 0.30)` cho cấu hình `0.30/0.20`:** dù hiệu quả ở `0.50/0.40`, trên `0.30/0.20` bộ này rơi hoàn toàn vào vùng bão hòa dưới ngưỡng chuyển tiếp và cho hành vi **trùng khớp 100%** với hàm chi phí cũ `OLD_EQUIV_REAL (0.435, 0.435, 0.130)`.
2. **Không khẳng định một bộ trọng số tối ưu duy nhất cho robot thật:** trên `0.30/0.20`, sự cải thiện chỉ xuất hiện khi $w_3/w_2 \ge 0.70$, đi kèm vách chuyển tiếp gắt về dao động chuyển mức ứng viên. Hai phương án hợp lý tùy mục tiêu vận hành:
   - **Phương án 1 — Chuyển sang dạng chuẩn hóa tương đương hàm cũ `(0.435, 0.435, 0.130)` (hoặc giữ hàm cũ ở mức `0.30/0.20`):** ít dao động chuyển mức nhất (`2.1` lần/phút trên `TEST_REAL`), bám sát quỹ đạo Nav2 nhất, chấp nhận độ lệch biên cao hơn (`P95 = 0.80` trong Gazebo, `0.092 s` che khuất tường trên `TEST_REAL`).
   - **Phương án 2 — Áp dụng bộ trọng số chuẩn hóa nâng tỷ số $w_3/w_2$:** chọn **`(0.15, 0.50, 0.35)`** ($w_3/w_2 = 0.70$, thắng `4/5` hồ sơ ưu tiên trên `DEV_REAL`, giảm `P95` `-6.4%` trong Gazebo và xóa che khuất tường trên `TEST_REAL` với dao động tăng nhẹ `+3.5%` `TV(ωz)`) hoặc **`(0.25, 0.40, 0.35)`** ($w_3/w_2 = 0.875$, giảm mạnh `P95` `-19.7%` trong Gazebo và `-6.6%` trên `TEST_REAL` nhưng chấp nhận tần suất chuyển mức cao hơn `44.5` lần/phút trên `TEST_REAL`).
3. **Kiến nghị kỹ thuật tiếp theo (Chương 5 — không tự ý sửa trong phiên này):** bổ sung thành phần phạt biến thiên góc $|\omega - \omega_{\text{prev}}|$ (hoặc hysteresis chuyển mức ứng viên) và chuẩn hóa việc xử lý $v_y$ khi bằng điểm $J_3 = 0$, trước khi tiến hành kiểm thử có giám sát trên robot thật.

- **Trạng thái Git:** không sửa bất kỳ file mã sản phẩm nào; chưa commit; chưa push.
