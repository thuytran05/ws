# Báo cáo Thí nghiệm Xây dựng, Chuẩn hóa và Khảo sát Trọng số Hàm Chi phí Dự báo Trường nhìn Hành khách (Chương 4 — Đồ án II)

## 1. Commit nền đã sử dụng (`CONFIRMED`)
- **Repository:** `/home/ws` (`thuytran05/ws`, nhánh `master`).
- **Commit nền:** `f311368c5d5b4572f9b071cd2c84734ada4f3aac` (`fix(tracking): đồng bộ vị trí lắp đặt camera sau`).
- **Trạng thái mã sản phẩm:** **Không sửa đổi** bất kỳ file mã nguồn sản phẩm nào (`velocity_guard.py`, `velocity_guard_node.py`, launch/config). Toàn bộ mã chuẩn hóa, kịch bản khảo sát, kết quả và đồ thị nằm gọn trong `src/person_tracking/experiments/predictive_fov_cost_eval/`.

---

## 2. Kết quả rà soát mã nguồn hiện tại (`CONFIRMED`)

Đã đọc trực tiếp `velocity_guard.py`, `velocity_guard_node.py`, `escort_navigation_real.launch.py`, `gazebo_escort_integration.launch.py`, `navigation_guard.yaml`, `navigation_guard_omni.yaml`, `corridor_turn_benchmark.py`, `places.json` và `22_10_c7.yaml`.

### 2.1. Xác minh thuật toán hiện hành
1. **Ước lượng vận tốc hành khách (`velocity_guard.py:831-861`):**
   - Vị trí trong `base_link`: $x_{\text{base}} = 0.20 - d$, $y_{\text{base}} = d \cdot e \cdot \tan(30^\circ)$.
   - Sai phân trên $0.02 \le \Delta t \le 0.25\text{ s}$, bù `/odom` tươi ($\le 0.25\text{ s}$):
     $$v_{x,\text{true}} = \frac{\Delta x_{\text{base}}}{\Delta t} + (v_{x,r} - \omega_{z,r} y_{\text{base}}), \qquad v_{y,\text{true}} = \frac{\Delta y_{\text{base}}}{\Delta t} + (v_{y,r} + \omega_{z,r} x_{\text{base}})$$
   - Kẹp tốc độ tối đa $0.70\text{ m/s}$, lọc EMA $\alpha = 0.25$, reset về $(0,0)$ nếu $\Delta t > 0.25\text{ s}$ hoặc $\Delta t < 0$.
2. **Dự báo vị trí robot và hành khách (`velocity_guard.py:896-927`):**
   - Horizon $0.8\text{ s}$ với 4 bước $\Delta t = 0.2\text{ s}$ tại $t \in \{0.2, 0.4, 0.6, 0.8\}\text{ s}$; tích phân Euler trạng thái robot $(r_x, r_y, r_\theta)$, ngoại suy tuyến tính hành khách, chiếu về `base_link` mới và tính $z_{\text{pred}} = -(x_b - 0.20)$, $e_{\text{pred}} = |(y_b / z_{\text{pred}}) / \tan(30^\circ)|$.
3. **Tập vận tốc ứng viên (`velocity_guard.py:871-894`):**
   - `w_options`: bắt đầu từ `[w_nav]`, bổ sung `[0.5*w_nav, 0.25*w_nav, 0.0]` khi $|\omega_n| > 0.04$, bổ sung `w_assist = clamp(w_nav + w_trim)` khi $|\omega_n| \le 0.12$ hoặc cùng dấu và chênh $> 0.01$.
   - `vy_options`: `[v_y_allowed, 0.0]` nếu $|v_{y,\text{allowed}}| > 10^{-4}$, ngược lại `[0.0]`.
   - 4 tỷ lệ vận tốc tiến $s_v \in \{1.0, 0.65, 0.35, 0.15\}$ (chỉ giữ $v_c > 10^{-4}$) × `vy_options` × `w_options`, cộng phương án quay tại chỗ $(0,0,\omega_n)$ nếu $|\omega_n| > 0.02$ và phương án dừng chờ $(0,0,0)$.
4. **Điều kiện kích hoạt (`velocity_guard.py:757`):** `predictive_fov_enabled == True` và $(|\omega_{\text{in}}| > 0.05 \lor |e| > 0.35 \lor \text{near\_edge})$.
5. **Ràng buộc trường nhìn (`velocity_guard.py:921-936`):** $z_{\text{pred}} > 0.40\text{ m}$; thường $e_{\text{pred}} \le 0.88$; phục hồi ($|e_0| > 0.88$) yêu cầu $e_{\text{pred}} < 0.95$ và $e_{\text{pred}}(0.8) < |e_0| - 0.015$.
6. **Phối hợp giảm tốc khoảng cách và các trần phụ (`velocity_guard.py:709-787`):** motion gate → chốt dừng khoảng cách $d \ge 2.5\text{ m}$ (chạy lại khi $d \le 2.2\text{ m}$) → giảm tốc tuyến tính $[2.0, 2.5]\text{ m}$ → bảo toàn độ cong khi $|\omega_{\text{in}}| > \omega_{\max}$ → `corner pacing` ($|\omega_{\text{in}}| > 0.10, d > 1.65\text{ m}$) → `pre-corner slowdown` theo `/scan` ($|\omega_{\text{in}}| > 0.25$, tường $< 0.85\text{ m}$, $d > 1.50\text{ m}$) → `_select_predictive_twist()`.

### 2.2. Các điểm khác biệt / bất nhất ghi nhận trong mã nguồn (chưa tự ý sửa)
1. **Hai cấu hình $\omega_{\max}$ trong repo:** `GuardLimits` / `VelocityGuardNode` dùng mặc định $v_{x,\max} = 0.50\text{ m/s}$, $\omega_{\max} = 0.40\text{ rad/s}$, `predictive_fov_enabled=False`; còn `escort_navigation_real.launch.py` dùng $v_{x,\max} = 0.30\text{ m/s}$, $\omega_{\max} = 0.20\text{ rad/s}$, `predictive_fov_enabled=True`, `allow_lateral_y=True`.
2. **Giới hạn độ sâu dự báo cứng `0.40 m` (`velocity_guard.py:921`):** chưa tham số hóa theo `min_depth_m` (ví dụ `0.60 m` nếu lắp Astra Pro). Đề xuất xem xét tham số hóa trong bản sửa tiếp theo.
3. **Tie-breaking (`velocity_guard.py:943`):** dùng so sánh chặt `<`, ưu tiên phương án xuất hiện trước trong thứ tự duyệt `candidates`.

---

## 3. Phân tích hàm chi phí hiện tại và cơ sở toán học chuẩn hóa

### 3.1. Phân tích hàm chi phí hiện tại
$$J_{\text{old}} = -2r + 5|\omega - \omega_n| + 1.5\max(0, E - 0.55)$$
- **Khác biệt đơn vị & thang đo:** $r \in [0, 1]$ (không thứ nguyên, biên độ `2.0`); $|\omega - \omega_n| \in [0, 2\omega_{\max}]$ (đơn vị `rad/s`, biên độ `4.0` tại $\omega_{\max}=0.40$ nhưng chỉ `2.0` tại $\omega_{\max}=0.20$); $\max(0, E - 0.55) \in [0, 0.40]$ (biên độ chỉ `0.60`).
- **Hạn chế cốt lõi:** (i) Tỷ lệ ưu tiên hiệu dụng bị phụ thuộc vào tham số $\omega_{\max}$ (trọng số góc tự trượt từ `60.6%` xuống `43.5%` khi đổi từ `0.40` sang `0.20 rad/s`); (ii) Thành phần giữ FOV $E$ có trọng số hiệu dụng quá nhỏ (`9.1%` tại $\omega_{\max}=0.40$) dù chưa có thực nghiệm đối chứng.

### 3.2. Hàm chi phí chuẩn hóa
$$J_1 = 1 - r, \qquad J_2 = \frac{|\omega - \omega_n|}{2\omega_{\max}}, \qquad J_3 = \frac{\max(0, E - 0.55)}{0.95 - 0.55}, \qquad J = w_1 J_1 + w_2 J_2 + w_3 J_3$$
với $w_1, w_2, w_3 \ge 0$ và $w_1 + w_2 + w_3 = 1$.
- **Chứng minh miền giá trị $[0, 1]$:**
  - $J_1 \in [0, 1]$: với $V > 10^{-4}$, $r \in \{0.15, 0.35, 0.65, 1.0\}$; với quay tại chỗ hoặc $V \le 10^{-4}$, $r = 0 \implies J_1 = 1$ (không chia cho 0).
  - $J_2 \in [0, 1]$: $\omega, \omega_n \in [-\omega_{\max}, \omega_{\max}]$ với $\omega_{\max} > 0 \implies |\omega - \omega_n| \le 2\omega_{\max}$.
  - $J_3 \in [0, 1]$: mọi phương án hợp lệ đều thỏa $E \le 0.88$ ($J_3 \le 0.825$) hoặc $E < 0.95$ ($J_3 < 1.0$).
- **Vai trò của $w_1 + w_2 + w_3 = 1$:** chuẩn hóa mức ưu tiên tương đối và loại bỏ các bộ trọng số cùng tỷ lệ, không phải ràng buộc kỹ thuật bắt buộc của thuật toán.

---

## 4. Bộ trọng số chuẩn hóa tương đương với hàm chi phí cũ (`CONFIRMED`)

Từ $J_{\text{old}} = (a_1 + a_2 + a_3)\left(w_{1,\text{old}} J_1 + w_{2,\text{old}} J_2 + w_{3,\text{old}} J_3\right) - 2$ với $a_1 = 2$, $a_2 = 10\omega_{\max}$, $a_3 = 0.6$:
- Với `guard_default` ($\omega_{\max} = 0.40\text{ rad/s}$): $a_1=2.0, a_2=4.0, a_3=0.6 \implies \mathbf{w_{\text{old}} = (0.303030,\; 0.606061,\; 0.090909)}$ ($w_3/w_2 = 0.150$).
- Với `escort_real_launch` ($\omega_{\max} = 0.20\text{ rad/s}$): $a_1=2.0, a_2=2.0, a_3=0.6 \implies \mathbf{w_{\text{old}} = (0.434783,\; 0.434783,\; 0.130435)}$ ($w_3/w_2 = 0.300$).

---

## 5. Kết quả kiểm chứng tính tương đương (`CONFIRMED`)

| Profile kiểm chứng | Số ca | Tổng đánh giá ứng viên | Prod == Wrapper | Khớp phương án chọn | Khớp thứ tự xếp hạng | Số ca bằng điểm | Lệch số thực | Miền J1,J2,J3 trong [0,1] | Từ chối omega_max<=0 |
|---|---:|---:|---:|---:|---:|---:|---:|:---:|:---:|
| `guard_default` (0.50/0.40) | 2,500 | 67,264 | **2500/2500** | **2500/2500** | **2500/2500** | 864 | **0** | **PASS** (J1:[0.0,1.0], J2:[0.0,0.5], J3:[0.0,0.991439]) | **PASS** |
| `escort_real_launch` (0.30/0.20) | 2,500 | 65,858 | **2500/2500** | **2500/2500** | **2500/2500** | 919 | **0** | **PASS** (J1:[0.0,1.0], J2:[0.0,0.5], J3:[0.0,0.979356]) | **PASS** |

Trên tập vòng kín `TEST` (16 lượt cho mỗi profile), `OLD_EQUIV` và `LEGACY_DIRECT` cũng trùng khớp **100% đến từng chữ số** ở mọi chỉ tiêu.

---

## 6. Phương pháp thiết kế và chia tập thí nghiệm

- **Khảo sát Offline (Phase B):** `1,000` tình huống cố định (`seed=202601`) trải đều 10 nhóm + 15 ca biên cho `66 + 1 = 67` cấu hình.
- **Tập Phát triển vòng kín `DEV` (Phase C):** `12` dạng kịch bản (`16` lượt/cấu hình, lặp 3 seed `[101, 102, 103]` cho 2 ca nhiễu), gồm `10` tuyến thật từ `places.json` trên **bản đồ thực nghiệm `22_10_c7.pgm`** và `2` tuyến rẽ 90° trên **bản đồ mô phỏng `corridor_turns.pgm`**. Chạy Giai đoạn 1 (`67` cấu hình, bước `0.1`) + Giai đoạn 2 (`35` cấu hình tinh lọc bước `0.05` quanh mọi vùng triển vọng, không giới hạn quanh `OLD_EQUIV`).
- **Tập Đánh giá độc lập `TEST` (Phase D — không dùng để chọn trọng số):** `8` dạng kịch bản độc lập (`16` lượt/cấu hình, lặp 5 seed `[201..205]` cho 2 ca nhiễu mạnh + drop 2% frame) trên tuyến chưa xuất hiện trong `DEV` (`gate_b2 -> security`, `gate_b1 -> checkin`, `info_desk -> food_court`, `info_desk -> toilet_1`, `corridor_turns` dừng đột ngột/sát mép `-0.68`, `food_court -> baggage` nhiễu, `gate_b2 -> checkin` khách chậm `0.21 m/s` + nhiễu).
- **Tiêu chí lựa chọn đăng ký trước (`config.json`):** `0` vi phạm vận tốc/FOV/va chạm, `completion_rate >= 90%`, `in_fov_ratio >= 95%`, `out_of_fov_time <= 0.50 s`, tối thiểu hóa khoảng cách thỏa hiệp Euclidean chuẩn hóa tới điểm utopia trên `DEV` theo 6 chỉ tiêu độc lập bình đẳng.

---

## 7. Bảng kết quả đầy đủ của 66 cấu hình simplex và `OLD_EQUIV` (`guard_default`)

| # | Config ID | w1 | w2 | w3 | DEV Comp | DEV In-FOV | DEV Time (s) | DEV P95 |e| | DEV Max |e| | DEV Yaw Dev (rad/s) | Offline Mean E | Offline Yaw Dev | Pareto |
|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|:---:|
| 1 | `W_00_00_100` | 0.000 | 0.000 | 1.000 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 2 | `W_00_10_90` | 0.000 | 0.100 | 0.900 | 100.0% | 100.00% | 32.26 | 0.4567 | 0.6200 | 0.02885 | 0.5044 | 0.10012 | Yes |
| 3 | `W_00_20_80` | 0.000 | 0.200 | 0.800 | 100.0% | 100.00% | 32.25 | 0.4590 | 0.6200 | 0.02819 | 0.5051 | 0.09846 | Yes |
| 4 | `W_00_30_70` | 0.000 | 0.300 | 0.700 | 100.0% | 100.00% | 32.23 | 0.4615 | 0.6200 | 0.02705 | 0.5078 | 0.09519 | Yes |
| 5 | `W_00_40_60` | 0.000 | 0.400 | 0.600 | 100.0% | 100.00% | 32.22 | 0.4680 | 0.6200 | 0.02498 | 0.5107 | 0.08791 | Yes |
| 6 | `W_00_50_50` | 0.000 | 0.500 | 0.500 | 100.0% | 100.00% | 32.18 | 0.4749 | 0.6200 | 0.02260 | 0.5242 | 0.05427 | Yes |
| 7 | `W_00_60_40` | 0.000 | 0.600 | 0.400 | 100.0% | 100.00% | 32.08 | 0.4893 | 0.6200 | 0.01788 | 0.5284 | 0.04916 | Yes |
| 8 | `W_00_70_30` | 0.000 | 0.700 | 0.300 | 100.0% | 100.00% | 32.06 | 0.5071 | 0.6347 | 0.01302 | 0.5369 | 0.04131 | Yes |
| 9 | `W_00_80_20` | 0.000 | 0.800 | 0.200 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5553 | 0.02787 | Yes |
| 10 | `W_00_90_10` | 0.000 | 0.900 | 0.100 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5553 | 0.02787 | Yes |
| 11 | `W_00_100_00` | 0.000 | 1.000 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 12 | `W_10_00_90` | 0.100 | 0.000 | 0.900 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 13 | `W_10_10_80` | 0.100 | 0.100 | 0.800 | 100.0% | 100.00% | 32.26 | 0.4569 | 0.6200 | 0.02879 | 0.5044 | 0.10000 | Yes |
| 14 | `W_10_20_70` | 0.100 | 0.200 | 0.700 | 100.0% | 100.00% | 32.24 | 0.4598 | 0.6200 | 0.02799 | 0.5054 | 0.09792 | Yes |
| 15 | `W_10_30_60` | 0.100 | 0.300 | 0.600 | 100.0% | 100.00% | 32.23 | 0.4627 | 0.6200 | 0.02669 | 0.5082 | 0.09407 | Yes |
| 16 | `W_10_40_50` | 0.100 | 0.400 | 0.500 | 100.0% | 100.00% | 32.19 | 0.4707 | 0.6200 | 0.02380 | 0.5225 | 0.05670 | Yes |
| 17 | `W_10_50_40` | 0.100 | 0.500 | 0.400 | 100.0% | 100.00% | 32.14 | 0.4817 | 0.6200 | 0.02127 | 0.5272 | 0.05040 | Yes |
| 18 | `W_10_60_30` | 0.100 | 0.600 | 0.300 | 100.0% | 100.00% | 32.07 | 0.5016 | 0.6347 | 0.01452 | 0.5330 | 0.04467 | Yes |
| 19 | `W_10_70_20` | 0.100 | 0.700 | 0.200 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5553 | 0.02787 | Yes |
| 20 | `W_10_80_10` | 0.100 | 0.800 | 0.100 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5553 | 0.02787 | Yes |
| 21 | `W_10_90_00` | 0.100 | 0.900 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 22 | `W_20_00_80` | 0.200 | 0.000 | 0.800 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 23 | `W_20_10_70` | 0.200 | 0.100 | 0.700 | 100.0% | 100.00% | 32.26 | 0.4571 | 0.6200 | 0.02870 | 0.5046 | 0.09979 | Yes |
| 24 | `W_20_20_60` | 0.200 | 0.200 | 0.600 | 100.0% | 100.00% | 32.23 | 0.4604 | 0.6200 | 0.02759 | 0.5064 | 0.09701 | Yes |
| 25 | `W_20_30_50` | 0.200 | 0.300 | 0.500 | 100.0% | 100.00% | 32.22 | 0.4658 | 0.6200 | 0.02589 | 0.5085 | 0.09333 | Yes |
| 26 | `W_20_40_40` | 0.200 | 0.400 | 0.400 | 100.0% | 100.00% | 32.18 | 0.4749 | 0.6200 | 0.02260 | 0.5242 | 0.05427 | Yes |
| 27 | `W_20_50_30` | 0.200 | 0.500 | 0.300 | 100.0% | 100.00% | 32.07 | 0.4944 | 0.6233 | 0.01640 | 0.5297 | 0.04783 | Yes |
| 28 | `W_20_60_20` | 0.200 | 0.600 | 0.200 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5548 | 0.02821 | Yes |
| 29 | `W_20_70_10` | 0.200 | 0.700 | 0.100 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5553 | 0.02787 | Yes |
| 30 | `W_20_80_00` | 0.200 | 0.800 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 31 | `W_30_00_70` | 0.300 | 0.000 | 0.700 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 32 | `W_30_10_60` | 0.300 | 0.100 | 0.600 | 100.0% | 100.00% | 32.26 | 0.4571 | 0.6200 | 0.02861 | 0.5046 | 0.09970 | Yes |
| 33 | `W_30_20_50` | 0.300 | 0.200 | 0.500 | 100.0% | 100.00% | 32.23 | 0.4610 | 0.6200 | 0.02716 | 0.5072 | 0.09580 | Yes |
| 34 | `W_30_30_40` | 0.300 | 0.300 | 0.400 | 100.0% | 100.00% | 32.20 | 0.4693 | 0.6200 | 0.02437 | 0.5191 | 0.06472 | Yes |
| 35 | `W_30_40_30` | 0.300 | 0.400 | 0.300 | 100.0% | 100.00% | 32.12 | 0.4832 | 0.6200 | 0.02035 | 0.5274 | 0.05008 | Yes |
| 36 | `W_30_50_20` | 0.300 | 0.500 | 0.200 | 100.0% | 100.00% | 32.05 | 0.5118 | 0.6382 | 0.01231 | 0.5392 | 0.03950 | Yes |
| 37 | `W_30_60_10` | 0.300 | 0.600 | 0.100 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5553 | 0.02787 | Yes |
| 38 | `W_30_70_00` | 0.300 | 0.700 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 39 | `W_40_00_60` | 0.400 | 0.000 | 0.600 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 40 | `W_40_10_50` | 0.400 | 0.100 | 0.500 | 100.0% | 100.00% | 32.26 | 0.4573 | 0.6200 | 0.02852 | 0.5048 | 0.09926 | Yes |
| 41 | `W_40_20_40` | 0.400 | 0.200 | 0.400 | 100.0% | 100.00% | 32.23 | 0.4627 | 0.6200 | 0.02669 | 0.5082 | 0.09407 | Yes |
| 42 | `W_40_30_30` | 0.400 | 0.300 | 0.300 | 100.0% | 100.00% | 32.18 | 0.4749 | 0.6200 | 0.02260 | 0.5242 | 0.05427 | Yes |
| 43 | `W_40_40_20` | 0.400 | 0.400 | 0.200 | 100.0% | 100.00% | 32.07 | 0.5016 | 0.6347 | 0.01452 | 0.5330 | 0.04467 | Yes |
| 44 | `W_40_50_10` | 0.400 | 0.500 | 0.100 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5553 | 0.02787 | Yes |
| 45 | `W_40_60_00` | 0.400 | 0.600 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 46 | `W_50_00_50` | 0.500 | 0.000 | 0.500 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 47 | `W_50_10_40` | 0.500 | 0.100 | 0.400 | 100.0% | 100.00% | 32.25 | 0.4590 | 0.6200 | 0.02819 | 0.5051 | 0.09846 | Yes |
| 48 | `W_50_20_30` | 0.500 | 0.200 | 0.300 | 100.0% | 100.00% | 32.22 | 0.4680 | 0.6200 | 0.02498 | 0.5107 | 0.08791 | Yes |
| 49 | `W_50_30_20` | 0.500 | 0.300 | 0.200 | 100.0% | 100.00% | 32.08 | 0.4893 | 0.6200 | 0.01788 | 0.5284 | 0.04916 | Yes |
| 50 | `W_50_40_10` | 0.500 | 0.400 | 0.100 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5553 | 0.02787 | Yes |
| 51 | `W_50_50_00` | 0.500 | 0.500 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 52 | `W_60_00_40` | 0.600 | 0.000 | 0.400 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 53 | `W_60_10_30` | 0.600 | 0.100 | 0.300 | 100.0% | 100.00% | 32.23 | 0.4604 | 0.6200 | 0.02759 | 0.5064 | 0.09701 | Yes |
| 54 | `W_60_20_20` | 0.600 | 0.200 | 0.200 | 100.0% | 100.00% | 32.18 | 0.4749 | 0.6200 | 0.02260 | 0.5242 | 0.05427 | Yes |
| 55 | `W_60_30_10` | 0.600 | 0.300 | 0.100 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5548 | 0.02821 | Yes |
| 56 | `W_60_40_00` | 0.600 | 0.400 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 57 | `W_70_00_30` | 0.700 | 0.000 | 0.300 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 58 | `W_70_10_20` | 0.700 | 0.100 | 0.200 | 100.0% | 100.00% | 32.23 | 0.4627 | 0.6200 | 0.02669 | 0.5082 | 0.09407 | Yes |
| 59 | `W_70_20_10` | 0.700 | 0.200 | 0.100 | 100.0% | 100.00% | 32.07 | 0.5016 | 0.6347 | 0.01452 | 0.5330 | 0.04467 | Yes |
| 60 | `W_70_30_00` | 0.700 | 0.300 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 61 | `W_80_00_20` | 0.800 | 0.000 | 0.200 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 62 | `W_80_10_10` | 0.800 | 0.100 | 0.100 | 100.0% | 100.00% | 32.18 | 0.4749 | 0.6200 | 0.02260 | 0.5242 | 0.05427 | Yes |
| 63 | `W_80_20_00` | 0.800 | 0.200 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 64 | `W_90_00_10` | 0.900 | 0.000 | 0.100 | 100.0% | 100.00% | 32.31 | 0.4427 | 0.6200 | 0.03315 | 0.5004 | 0.10880 | Yes |
| 65 | `W_90_10_00` | 0.900 | 0.100 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5845 | 0.8284 | 0.00858 | 0.5661 | 0.02787 |  |
| 66 | `W_100_00_00` | 1.000 | 0.000 | 0.000 | 100.0% | 100.00% | 32.04 | 0.5836 | 0.8159 | 0.00887 | 0.5628 | 0.03734 |  |
| 67 | `OLD_EQUIV` | 0.303 | 0.606 | 0.091 | 100.0% | 100.00% | 32.02 | 0.5373 | 0.7060 | 0.00850 | 0.5553 | 0.02787 | Yes |

---

## 8. Kết quả khảo sát chi tiết (Giai đoạn 2, bước `0.05`) và kiểm tra độ nhạy

### Top 10 cấu hình cân bằng nhất trên `DEV` (tổng 102 cấu hình)
| Config ID | w1 | w2 | w3 | w3/w2 | DEV Time (s) | DEV P95 |e| | DEV Max |e| | DEV Yaw Dev (rad/s) | Utopia Dist |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `R_05_65_30` | 0.05 | 0.65 | 0.30 | 0.462 | 32.06 | 0.5034 | 0.6347 | 0.01379 | 0.2017 |
| `R_20_55_25` | 0.20 | 0.55 | 0.25 | 0.455 | 32.06 | 0.5041 | 0.6347 | 0.01359 | 0.2020 |
| `R_35_45_20` | 0.35 | 0.45 | 0.20 | 0.444 | 32.06 | 0.5046 | 0.6347 | 0.01342 | 0.2022 |
| `R_30_45_25` | 0.30 | 0.45 | 0.25 | 0.556 | 32.07 | 0.4983 | 0.6335 | 0.01529 | 0.2057 |
| `R_15_55_30` | 0.15 | 0.55 | 0.30 | 0.545 | 32.07 | 0.4987 | 0.6335 | 0.01519 | 0.2057 |
| `R_00_65_35` | 0.00 | 0.65 | 0.35 | 0.538 | 32.07 | 0.4991 | 0.6335 | 0.01510 | 0.2058 |
| `W_00_70_30` | 0.00 | 0.70 | 0.30 | 0.429 | 32.06 | 0.5071 | 0.6347 | 0.01302 | 0.2059 |
| `R_45_35_20` | 0.45 | 0.35 | 0.20 | 0.571 | 32.07 | 0.4967 | 0.6314 | 0.01564 | 0.2068 |
| `R_05_60_35` | 0.05 | 0.60 | 0.35 | 0.583 | 32.07 | 0.4962 | 0.6268 | 0.01580 | 0.2073 |
| `W_10_60_30` | 0.10 | 0.60 | 0.30 | 0.500 | 32.07 | 0.5016 | 0.6347 | 0.01452 | 0.2081 |

### Độ nhạy các lân cận $\pm 0.05$ quanh `R_05_65_30` trên `DEV`
| Config ID | w1 | w2 | w3 | DEV Time (s) | DEV P95 |e| | DEV Max |e| | DEV Yaw Dev (rad/s) |
|---|---:|---:|---:|---:|---:|---:|---:|
| `R_00_65_35` | 0.00 | 0.65 | 0.35 | 32.07 | 0.4991 | 0.6335 | 0.01510 |
| `W_00_70_30` | 0.00 | 0.70 | 0.30 | 32.06 | 0.5071 | 0.6347 | 0.01302 |
| `R_05_60_35` | 0.05 | 0.60 | 0.35 | 32.07 | 0.4962 | 0.6268 | 0.01580 |
| `R_05_70_25` | 0.05 | 0.70 | 0.25 | 32.02 | 0.5320 | 0.6635 | 0.00924 |
| `W_10_60_30` | 0.10 | 0.60 | 0.30 | 32.07 | 0.5016 | 0.6347 | 0.01452 |
| `R_10_65_25` | 0.10 | 0.65 | 0.25 | 32.05 | 0.5138 | 0.6465 | 0.01190 |

Biến thiên trên vùng lân cận $\pm 0.05$ rất mượt: thời gian hoàn thành chỉ dao động $\pm 0.08\%$ (`32.02–32.07 s`), `P95 |e|` biến thiên liên tục trong `[0.4962, 0.5320]`, không có điểm gãy hay mất ổn định.

---

## 9. Phân tích ảnh hưởng của từng trọng số

- **Tăng $w_1$:** Vì ở camera sau, tiến nhanh hơn làm tăng $z_{\text{pred}}$ nên thường *đồng thời* giảm độ lệch góc $|y_b/z_{\text{pred}}|$; do đó trên phần lớn khung hình, ứng viên $s_v = 1.0$ tối ưu cả $J_1$ lẫn $J_3$. Hành vi trên miền simplex vì vậy được chi phối mạnh bởi **tỷ số $w_3 / w_2$**. Tuy nhiên, nếu bỏ $J_2, J_3$ ($w_1 = 1$), `P95 |e|` trên `TEST` xấu đi mạnh (`0.6571`). Nên giữ $w_1 > 0$ để bảo đảm ưu tiên tiến độ ở các tình huống biên hiếm gặp.
- **Tăng $w_2$:** Giảm mạnh sai lệch góc `|ω - ω_n|` (`0.0332 -> 0.0085 rad/s` trên `DEV`), giúp robot bám sát quỹ đạo Nav2 và đi nhanh nhất; nhưng khi $w_2 \gg w_3$ (như `OLD_EQUIV` có $w_3/w_2 = 0.15$ hoặc bỏ $w_3$), robot quay gắt đẩy khách ra sát biên và gây mất quan sát trong khúc cua nhiễu (`test_08`).
- **Tăng $w_3$:** Giảm mạnh `P95 |e|` (`0.5845 -> 0.4427` trên `DEV`; `0.6616 -> 0.4634` trên `TEST`) và loại bỏ hoàn toàn mất quan sát trên `TEST` (`0.794 s -> 0.000 s`); nhưng nếu đặt $w_3 = 1$ (bỏ $J_1, J_2$) thì sai lệch góc tăng gấp đôi (`0.0427 rad/s`) và thời gian hoàn thành chậm nhất (`52.44 s`).

---

## 10. Phân tích Pareto và các trường hợp suy giảm / thất bại

- Trên `DEV`, do các ràng buộc cứng `0.88 / 0.95 / 0.015` và giảm tốc khoảng cách `[2.0, 2.5] m`, cả 102 cấu hình đều hoàn thành `100%` và giữ FOV `100%`; sự đánh đổi Pareto thực tế nằm trên đường cong lồi giữa `P95 |e|` và `|ω - ω_n|` (`fig05_pareto_frontier.pdf`).
- **Trường hợp suy giảm thực nghiệm ghi nhận trên `TEST`:**
  - Kịch bản `test_08_noisy_slow_right` (`5` seed `s201..s205`, tuyến thực nghiệm `gate_b2 -> checkin` trên `22_10_c7.pgm`, khách đi chậm `0.21 m/s` + nhiễu): **`OLD_EQUIV` / `LEGACY_DIRECT` bị suy giảm ở cả 5/5 seed** với `18–21` lần chớp mất quan sát/che khuất tường mỗi lượt (tổng `99` lần, `2.40–2.70 s` ngoài FOV/lượt, trung bình toàn tập TEST `0.794 s`), `P95 |e| = 0.738–0.755` và phải dừng `1.95–2.30 s`/lượt.
  - `ONLY_W2` và `NO_W3` (`w_3 = 0`) cũng bị mất quan sát (`0.053 s`) và tăng thời gian dừng (`0.18 s`).
  - `PROPOSED` (`(0.05, 0.65, 0.30)`) đạt `0` lần mất quan sát trên cả `5/5` seed `test_08` và toàn bộ `16/16` lượt `TEST`.
  - Ở profile bảo thủ `escort_real_launch` (`0.30 m/s, 0.20 rad/s`), tốc độ góc quá nhỏ ($9.2^\circ$ trên $0.8\text{ s}$) nên mọi cấu hình cho kết quả tương đồng (`100%`, `58.61 s`, `fov=99.55%`).

---

## 11. Bộ trọng số đề xuất và căn cứ lựa chọn

- **Bộ trọng số đề xuất từ quy tắc tiền-đăng ký trên `DEV`:** **`(w1, w2, w3) = (0.05, 0.65, 0.30)`** (`R_05_65_30`, `utopia_dist = 0.2017`).
- **Dải cấu hình tương đương:** Các cấu hình dọc đường đẳng tỷ số $w_3/w_2 \in [0.44, 0.50]$ với $w_1 > 0$, gồm `(0.05, 0.65, 0.30)`, `(0.20, 0.55, 0.25)` và `(0.35, 0.45, 0.20)` (sai khác `< 0.2%` về `P95 |e|` và `< 0.01 s` về thời gian trên `DEV`). Do đó **không khẳng định một điểm duy nhất là tối ưu tuyệt đối**; `(0.05, 0.65, 0.30)` là đại diện đạt điểm thỏa hiệp cao nhất trên `DEV` (và `(0.20, 0.55, 0.25)` là phương án thay thế trực tiếp nếu muốn ưu tiên trọng số $w_1$ lớn hơn).

---

## 12 & 13. So sánh cấu hình đề xuất với cấu hình hiện tại trên tập đánh giá độc lập (`TEST`)

| Cấu hình | (w1, w2, w3) | Profile | Comp | In-FOV (%) | Out-FOV Events | Out-FOV Time (s) | Time Succ (s) | P95 |e| | Max |e| | Stop Time (s) | Yaw Dev (rad/s) |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `PROPOSED` | (0.050, 0.650, 0.300) | guard_default (0.50/0.40) | 100.0% (16/16) | 100.00% | 0 | 0.000 | 52.17 | 0.5309 | 0.7069 | 0.01 | 0.0214 |
| `OLD_EQUIV` | (0.303, 0.606, 0.091) | guard_default (0.50/0.40) | 100.0% (16/16) | 98.96% | 99 | 0.794 | 51.99 | 0.6122 | 0.8152 | 0.67 | 0.0106 |
| `LEGACY_DIRECT` | (0.303, 0.606, 0.091) | guard_default (0.50/0.40) | 100.0% (16/16) | 98.96% | 99 | 0.794 | 51.99 | 0.6122 | 0.8152 | 0.67 | 0.0106 |
| `ONLY_W1_100_0_0` | (1.000, 0.000, 0.000) | guard_default (0.50/0.40) | 100.0% (16/16) | 100.00% | 0 | 0.000 | 52.09 | 0.6571 | 0.8611 | 0.14 | 0.0130 |
| `ONLY_W2_0_100_0` | (0.000, 1.000, 0.000) | guard_default (0.50/0.40) | 100.0% (16/16) | 99.93% | 15 | 0.053 | 52.07 | 0.6616 | 0.8693 | 0.18 | 0.0126 |
| `ONLY_W3_0_0_100` | (0.000, 0.000, 1.000) | guard_default (0.50/0.40) | 100.0% (16/16) | 100.00% | 0 | 0.000 | 52.44 | 0.4634 | 0.6800 | 0.01 | 0.0427 |
| `NO_W1_0_50_50` | (0.000, 0.500, 0.500) | guard_default (0.50/0.40) | 100.0% (16/16) | 100.00% | 0 | 0.000 | 52.33 | 0.4940 | 0.6800 | 0.01 | 0.0313 |
| `NO_W2_50_0_50` | (0.500, 0.000, 0.500) | guard_default (0.50/0.40) | 100.0% (16/16) | 100.00% | 0 | 0.000 | 52.44 | 0.4634 | 0.6800 | 0.01 | 0.0427 |
| `NO_W3_50_50_0` | (0.500, 0.500, 0.000) | guard_default (0.50/0.40) | 100.0% (16/16) | 99.93% | 15 | 0.053 | 52.07 | 0.6616 | 0.8693 | 0.18 | 0.0126 |
| `REAL_PROPOSED` | (0.050, 0.650, 0.300) | escort_real (0.30/0.20) | 100.0% (16/16) | 99.55% | 63 | 0.344 | 58.61 | 0.5645 | 0.8083 | 0.33 | 0.0101 |
| `REAL_OLD_EQUIV` | (0.435, 0.435, 0.130) | escort_real (0.30/0.20) | 100.0% (16/16) | 99.55% | 63 | 0.344 | 58.61 | 0.5645 | 0.8083 | 0.33 | 0.0101 |
| `REAL_LEGACY_DIRECT` | (0.435, 0.435, 0.130) | escort_real (0.30/0.20) | 100.0% (16/16) | 99.55% | 63 | 0.344 | 58.61 | 0.5645 | 0.8083 | 0.33 | 0.0101 |

---

## 14. Danh mục 10 biểu đồ phục vụ Chương 4 (PDF vector + PNG trong `figures/`)

1. `fig01_simplex_grid_66.{pdf,png}` — Lưới 66 cấu hình, 35 điểm tinh lọc, đường đẳng tỷ số $w_3/w_2 \approx 0.46$.
2. `fig02_ternary_fov_p95_offset.{pdf,png}` — Biểu đồ tam giác độ lệch ngang `P95 |e|` trên `DEV`.
3. `fig03_ternary_nav_time.{pdf,png}` — Biểu đồ tam giác thời gian hoàn thành trên `DEV`.
4. `fig04_ternary_yaw_deviation.{pdf,png}` — Biểu đồ tam giác sai lệch vận tốc góc trên `DEV`.
5. `fig05_pareto_frontier.{pdf,png}` — Biên Pareto 2 panel (`DEV` vòng kín và `Offline` 1.000 ca).
6. `fig06_turn_offset_timeseries.{pdf,png}` — Độ lệch ngang $e(t)$ khi rẽ 90° (`test_04` và `test_08 s201`).
7. `fig07_turn_distance_timeseries.{pdf,png}` — Khoảng cách hành khách $d(t)$ theo thời gian (`2.0 / 2.2 / 2.5 m`).
8. `fig08_velocity_before_after.{pdf,png}` — Vận tốc tiến và vận tốc góc trước/sau `VelocityGuard`.
9. `fig09_old_vs_proposed_comparison.{pdf,png}` — So sánh `OLD_EQUIV`, `PROPOSED` và các cấu hình ablation trên `TEST`.
10. `fig10_compute_latency.{pdf,png}` — Phân phối và đối chiếu thời gian tính toán (offline + ROS 2 20 Hz).

---

## 15. Hiệu năng tính toán, an toàn chuyển động và phân cấp kiểm thử

| Môi trường đo | Số mẫu | Mean (ms) | Median (ms) | P95 (ms) | P99 (ms) | Max (ms) | >50 ms | Tần số thực tế |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Offline `VelocityGuard` cũ (`J_old`) | 5,000 | 0.0696 | 0.0760 | 0.0954 | 0.1106 | 0.1826 | 0 | N/A (offline) |
| Offline chuẩn hóa `OLD_EQUIV` | 5,000 | 0.0761 | 0.0834 | 0.1044 | 0.1165 | 0.1658 | 0 | N/A (offline) |
| Offline chuẩn hóa `PROPOSED` | 5,000 | 0.0763 | 0.0834 | 0.1043 | 0.1217 | 0.1909 | 0 | N/A (offline) |
| **ROS 2 `VelocityGuardNode` thật (`ROS_DOMAIN_ID=42`)** | 25 | **0.2343** | **0.2601** | **0.2708** | N/A | **0.2763** | **0** | **20.0 Hz** (mean_dt=50.0 ms) |

- **An toàn chuyển động:** `6/6` kịch bản an toàn đều **PASS** (`camera_not_ready`, dừng $d \ge 2.5\text{ m}$, chốt giữ tại $2.35\text{ m}$, chạy lại tại $2.15\text{ m}$, timeout quan sát $> 0.40\text{ s}$, không có phương án hợp lệ → `ESCORT_PREDICTIVE_FOV_WAIT`), `0` vi phạm giới hạn vận tốc, `0` vi phạm ràng buộc FOV.
- **Phân cấp kiểm thử:**
  - Tính toán offline: **PASS**.
  - Mô phỏng vòng kín 2D trên bản đồ `22_10_c7.pgm` & `corridor_turns.pgm`: **PASS** (mô hình hình học + raycast tường 2D, không chạy YOLO trên RGB-D thật).
  - ROS 2 container (`ROS_DOMAIN_ID=42`, `/home/ws/install`): **PASS** (`VelocityGuardNode` 20.0 Hz thực tế, `max = 0.276 ms`; mã sản phẩm không đổi nên bộ regression `378 PASS` ở commit `f311368` vẫn bảo toàn).
  - Gazebo full-stack mới với trọng số đề xuất: **NOT TESTED**.
  - Phần cứng robot thật: **NOT TESTED**.

---

## 16. Các giới hạn của thí nghiệm
1. Mô phỏng vòng kín dùng mô hình hình học 2D + raycast tường (có nhiễu Gaussian và rơi khung hình 2%), chưa bao gồm sai số phát hiện YOLO Pose, người lạ che khuất động hay trượt bánh mecanum thực tế.
2. Bộ điều khiển cục bộ mô phỏng đặc tính lệnh MPPI (`navigation_guard.yaml`), chưa chạy trực tiếp `nav2_mppi_controller` trong Gazebo cho 102 cấu hình.
3. Không khẳng định bộ trọng số đề xuất là tối ưu cho mọi điều kiện thực tế; đề xuất bước tiếp theo sau khi duyệt là chạy đối chứng Gazebo MPPI Omni rồi thử nghiệm có giám sát trên robot thật.

---

## 17 & 18. File đã tạo và trạng thái Git
- **Mã sản phẩm sửa đổi:** `0` file.
- **Thư mục thí nghiệm duy nhất:** `src/person_tracking/experiments/predictive_fov_cost_eval/` (`config.json`, `cost_eval_core.py`, `run_experiments.py`, `plot_results.py`, `REPORT_PREDICTIVE_FOV_COST.md`, `results/*`, `figures/*`).
- **Chưa áp dụng vào mã sản phẩm; chưa commit; chưa push.**
