# Báo cáo Backup Thuật toán Dự báo FOV và Khảo sát Điều khiển Không Dự báo với Vùng Chết Liên Tục

## 1. Bối cảnh, Backup Phiên bản Dự báo và Nhánh Phát triển (`CONFIRMED`)

### 1.1. Trạng thái Git nền và bản sao lưu độc lập
- **Repository / Commit nền đã xác minh:** `thuytran05/ws`, `HEAD == origin/master == 7a4ddf77853810e998fe0a6cb5870cbdf7978e22` (working tree sạch trước khi tạo backup).
- **Bảo toàn đầy đủ:** Cả mã sản phẩm lẫn 3 thư mục khảo sát dự báo FOV (`predictive_fov_cost_eval/`, `predictive_fov_real_profile_eval/`, `predictive_fov_gazebo_map_eval/` — bao gồm bộ trọng số chuẩn hóa `(0.15, 0.50, 0.35)` trong mã khảo sát) đều được giữ nguyên trạng.
- **Các điểm sao lưu đã tạo (chưa push lên remote chờ phê duyệt):**
  - Nhánh backup local: `backup/predictive-fov-20261224` → `7a4ddf77853810e998fe0a6cb5870cbdf7978e22`
  - Tag backup local (annotated): `backup-predictive-fov-20261224` → `7a4ddf77853810e998fe0a6cb5870cbdf7978e22`
  - Git bundle độc lập ngoài repo: `/home/thuytran/Backups/ws-predictive-fov-20261224.bundle` (`67 MiB`, chứa toàn bộ lịch sử của `master`, `backup/predictive-fov-20261224`, `refs/tags/backup-predictive-fov-20261224`, đã xác minh `git bundle verify` đạt **`okay`**).
- **Nhánh phát triển hiện tại:** `experiment/reactive-fov-deadband` (tạo từ `7a4ddf77853810e998fe0a6cb5870cbdf7978e22`). Nhánh `master` **không bị sửa đổi**, `0` file mã sản phẩm bị chỉnh sửa.

### 1.2. Hướng dẫn khôi phục nhanh từ backup
```bash
# Cách 1: Khôi phục từ nhánh hoặc tag local trong repo
git -C /home/thuytran/ws checkout backup/predictive-fov-20261224
# hoặc tạo nhánh mới từ tag:
git -C /home/thuytran/ws checkout -b restore-predictive backup-predictive-fov-20261224

# Cách 2: Khôi phục độc lập hoàn toàn từ file Git bundle ngoài repo
git clone /home/thuytran/Backups/ws-predictive-fov-20261224.bundle /tmp/ws-restored
git -C /tmp/ws-restored checkout backup-predictive-fov-20261224
```

---

## 2. Kết quả Kiểm tra Mã nguồn & Cấu hình Runtime Hiện hành (`CONFIRMED`)

| Tham số | Giá trị mặc định `GuardLimits` / `VelocityGuardNode` | Ghi đè bởi `escort_navigation_real.launch.py` (& `ui_demo_gazebo.launch.py`) | Ghi đè bởi `gazebo_escort_integration.launch.py` | Ghi đè bởi YAML (`navigation_guard.yaml`) | Giá trị hiệu lực thực tế trên xe thật / demo |
|---|---:|---:|---:|---:|---:|
| `predictive_fov_enabled` | `False` | **`true`** (`:247-250`) | Không (`False`) | Không | **`True`** |
| `deadband_offset` | `0.08` | Không | Không | Không | **`0.08`** |
| `trim_kp` | `0.35` | Không | Không | Không | **`0.35`** |
| `trim_angular_max` | `0.20` | Không | Không | Không | **`0.20 rad/s`** |
| `near_edge_threshold` | `0.70` | Không | Không | Không | **`0.70`** |
| `near_edge_linear_scale` | `0.50` | Không | Không | Không | **`0.50`** |
| `max_linear_x / y / angular_z` | `0.50 / 0.20 / 0.40` | **`0.30 / 0.20 / 0.20`** (`allow_lateral_y=true`) | Không (`0.50/0.20/0.40`) | Chỉ áp cho Nav2 | **`0.30 / 0.20 / 0.20`** |

### Phát hiện quan trọng về khớp nối `near_edge` giữa Perception và VelocityGuard (`CONFIRMED`)
- Trong `velocity_guard.py:746`:
  `near_edge = bool(self.last_valid_observation.get("near_edge", False)) or abs(offset) > self.limits.near_edge_threshold`
  và trong `evaluate_resume_readiness()` (`velocity_guard.py:641-644`) kiểm tra đồng thời `abs(offset) >= near_edge_threshold` **và** `bool(obs.get("near_edge", False))`.
- Trong perception thật `multi_person_tracker.py:601,613-618`, `obs["near_edge"]` dùng hằng số **`horizontal_offset_threshold = 0.70`** kèm điều kiện cắt biên bbox (`edge_margin_ratio = 0.05` khi `|e| > 0.35`). Các nguồn mô phỏng (`fake_passenger_cli.py:306`, `run_gazebo_map_benchmark.py:470,485`) cũng đặt cứng `abs(offset) > 0.70`. Cờ này còn được `passenger_lock_manager.py:469,510,922` dùng để phân loại `OUT_OF_FOV` và phát vào `session_state["near_edge"]` (kiểm tra bởi `nav_command_node.py:2011`).
- **Hệ quả:** Tăng `near_edge_threshold` lên `0.75` hoặc `0.80` **chỉ riêng trong `VelocityGuard` hoàn toàn không có tác dụng** vì `obs["near_edge"]` từ perception đã bật `True` ngay tại `|e| > 0.70`, làm biểu thức `OR` luôn bằng `True` (đã chứng minh bằng unit test `test_perception_near_edge_masks_higher_guard_threshold` và Giai đoạn 3 `S3_GUARDONLY`).

---

## 3. Khảo sát 2D Vòng kín 3 Giai đoạn trên `DEV_REAL` (`CONFIRMED`, **Mô phỏng 2D — không phải Gazebo**)

Tất cả unit test trong `test_reactive_fov_deadband.py` đạt **`6/6 PASS`**. Khảo sát 2D sử dụng đúng tập `DEV_REAL` (`18` lượt, `14` loại kịch bản trên `22_10_c7` và `corridor_turns`) và giới hạn robot thật (`0.30 / 0.20 / 0.20`, `allow_lateral_y=True`, `camera_x=+0.20 m`, `HFOV=60°`, `20 Hz`), bảo toàn 100% cơ chế an toàn khoảng cách (`2.0–2.5 m`, dừng `2.50 m`, phục hồi `2.20 m`), quy ước dấu camera sau và `NAV2_EDGE_TURNING_CONFLICT_STOP`.

### 3.1. Giai đoạn 1: Quy luật bước nhảy (A) vs Vùng chết liên tục (B) & lưới 30 tổ hợp `(b × Kp)` (`stage1_2d_dev_real.csv`, `fig01`, `fig02`)
*(Lưu ý: cả 35 cấu hình đều đạt `15/18` — cùng `3` lượt `rdev_12_noisy_left` quá hạn thời gian 2D ở `0.30 m/s`; `0` va chạm, `0` vi phạm vận tốc.)*

| Cấu hình (2D `DEV_REAL`, 18 lượt) | Quy luật | `geom` / `wall` (s) | Dừng chung 15 ca (s) | `TV(ωz)/s` | Triệt tiêu Nav2 TB (s) | Đảo chiều Nav2 TB (s) | Yaw Dev (rad/s) | P95 / Max `|e|` | `|e|≤0.50` / `>0.70` |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `BASE_PRED_OFF` (`0.08, 0.35`) | Bước nhảy A | `0.00 / 0.00` | `1.94` | `0.118` | `14.82` | `3.77` | `0.0590` | `0.504 / 0.792` | `92.0% / 1.7%` |
| `BASE_PRED_LEGACY` | Dự báo `J_old` | `0.00 / 3.00` | `0.45` | `0.199` | `30.57` | `5.98` | `0.0207` | `0.532 / 0.850` | `89.4% / 1.9%` |
| `BASE_PRED_NEW` `(15/50/35)` | Dự báo chuẩn hóa | `0.00 / 1.30` | `0.42` | `0.207` | `30.90` | `5.95` | `0.0215` | `0.526 / 0.845` | `89.5% / 1.6%` |
| `STEP_b030_kp035` | Bước nhảy A | `0.00 / 0.00` | `1.95` | `0.114` | `5.76` | `1.76` | `0.0336` | `0.508 / 0.792` | `92.1% / 1.8%` |
| `CONT_b30_kp035` | **Liên tục B** | `0.00 / 0.00` | `2.36` | **`0.079`** (`-31%`) | **`2.88`** (`-50%`) | **`0.34`** (`-81%`) | **`0.0186`** | `0.538 / 0.831` | `89.9% / 2.0%` |
| `STEP_b050_kp035` | Bước nhảy A | `0.00 / 0.20` | `1.96` | `0.121` | `3.06` | `0.68` | `0.0158` | `0.534 / 0.793` | `90.1% / 1.8%` |
| `CONT_b50_kp035` | **Liên tục B** | `0.00 / 0.00` | `2.60` | **`0.078`** (`-36%`) | **`2.10`** (`-31%`) | **`0.02`** (`-97%`) | **`0.0097`** | `0.564 / 0.916` | `88.3% / 2.6%` |
| **`CONT_b30_kp100`** ★ | **Liên tục B** | `0.00 / 0.00` | `1.94` | `0.092` | `4.25` | `0.98` | `0.0265` | `0.514 / 0.793` | `92.2% / 1.7%` |
| **`CONT_b40_kp050`** ★ | **Liên tục B** | `0.00 / 0.00` | `2.33` | **`0.081`** | **`2.36`** | **`0.24`** | **`0.0148`** | `0.544 / 0.825` | `89.2% / 2.0%` |
| **`CONT_b50_kp075`** ★ | **Liên tục B** | `0.00 / 0.00` | `2.39` | **`0.083`** | **`2.09`** | **`0.14`** | **`0.0122`** | `0.552 / 0.832` | `88.4% / 2.0%` |
| `CONT_b60_kp020..100` (loại) | Liên tục B | `0.00 / 0–0.20` | `2.5–3.0` | `0.061–0.080` | `1.10–2.18` | `0.00–0.03` | `0.006–0.009` | `Max = 0.913–0.989` | `>0.7: 2.6–5.2%` |

- **Kết luận Giai đoạn 1:** Quy luật vùng chết liên tục B loại bỏ bước nhảy gián đoạn $K_p \cdot b$ tại biên vùng chết, giảm rõ rệt `TV(ωz)/s` (`-31%` đến `-36%`), giảm triệt tiêu Nav2 (`-31%` đến `-50%`) và giảm đảo chiều Nav2 (`-81%` đến `-97%`) so với Quy luật A cùng `b`. Vùng `b = 0.08–0.20` vẫn triệt tiêu Nav2 nhiều (`3.31–15.47 s`), còn `b = 0.60` đẩy `Max |e|` sát biên `1.0` (`0.913–0.989`). Chọn 3 đại diện Pareto `CONT_b30_kp100`, `CONT_b40_kp050`, `CONT_b50_kp075` sang Giai đoạn 2.

### 3.2. Giai đoạn 2: Giới hạn hiệu chỉnh `trim_angular_max ∈ {0.05, 0.10, 0.15, 0.20}` (`stage2_2d_dev_real.csv`, `fig03`)
- **`0.05 rad/s` (LOẠI — KHÔNG AN TOÀN):** làm rớt tỷ lệ hoàn thành (`14/18`), phát sinh **`1.05–3.30 s` mất FOV hình học** + **`1.75–1.95 s` khuất tường** (`Max |e| = 1.000`). Đặc biệt, vì điều kiện `NAV2_EDGE_TURNING_CONFLICT_STOP` kiểm tra `delta_omega < -0.05` (nghiêm ngặt `<`), kẹp `trim_angular_max = 0.05` **vô hiệu hóa ngầm** cơ chế dừng xung đột biên (`edge = 0.00 s`).
- **`0.10 rad/s`:** an toàn (`0.00 s` mất quan sát) nhưng `Max |e|` tăng lên `0.853–0.866` và thời gian dừng biên tăng (`31.55–32.65 s`).
- **`0.15 rad/s` (CHỌN):** giữ `0.00 s` mất FOV/khuất tường, `Max |e| = 0.817–0.832`, đạt đủ lực kéo `0.15 rad/s` tại đúng mép `|e| = 0.70` đối với `b=0.40/Kp=0.50` và `b=0.50/Kp=0.75`, đồng thời vẫn chừa dư địa `0.05 rad/s` dưới trần `max_angular_z = 0.20 rad/s` để giảm nguy cơ đảo chiều Nav2 khi rẽ mạnh.

### 3.3. Giai đoạn 3: Bảo vệ gần biên `near_edge_threshold × near_edge_linear_scale` (`stage3_2d_dev_real.csv`, `fig04`)
- **Chứng minh thực nghiệm khớp nối Perception–Guard:** `S3_GUARDONLY` (`ne=0.75 / 0.80` chỉ sửa ở `VelocityGuard`, perception giữ `0.70`) cho kết quả **trùng khớp từng chữ số** với `ne=0.70` (`ne_eff = 1.65 s`, `wall = 0.00 s`, `stop = 23.783 s`).
- **Khi đồng bộ cả perception + guard (`S3_SYNC`):** tăng `near_edge_threshold` từ `0.70 → 0.75 → 0.80` làm **phát sinh khuất tường từ `0.00 s` lên `0.80–0.95 s` rồi `1.85–2.10 s`** vì làm chậm thời điểm hãm tốc gần biên. Thay đổi `near_edge_linear_scale` (`0.30 / 0.50 / 0.70`) tạo khác biệt `< 0.01 s`.
- **Quyết định đóng băng trước kiểm chứng độc lập:** giữ nguyên `near_edge_threshold = 0.70`, `near_edge_linear_scale = 0.50`, `trim_angular_max = 0.15`, đóng băng 3 cấu hình `rx_b30_kp100_tm15`, `rx_b40_kp050_tm15`, `rx_b50_kp075_tm15`.

### 3.4. Đối chứng 2D `TEST_REAL` (18 lượt 2D chưa dùng khi chọn tham số — `test_real_2d_frozen.csv`)
Cả 6 cấu hình đạt `18/18` (`0.00 s` mất FOV hình học): `rx_b40_kp050_tm15` giảm `TV(ωz)/s` xuống **`0.106`** (vs `0.232` `PRED_OFF` và `0.276` `PRED_NEW`), giảm triệt tiêu Nav2 xuống **`2.41 s`** (vs `14.63 s` `PRED_OFF` và `7.95 s` `PRED_NEW`), giữ `Max |e| = 0.731` (tốt hơn `PRED_NEW` `0.799`).

---

## 4. Kiểm chứng Thực tế trên Gazebo Harmonic + Nav2 MPPI Omni (`airport_22_10_c7.sdf`, `ROS_DOMAIN_ID=42`, `CONFIRMED`)

Toàn bộ lượt Gazebo sử dụng lại nguyên vẹn `airport_22_10_c7.sdf`, Nav2 MPPI Omni thật, `collision_monitor` là publisher duy nhất trên `/cmd_vel`, `RTF = 1.00`, `0` va chạm, `0` vi phạm vận tốc, `0` chu kỳ tính `> 50 ms`.

### 4.1. Chẩn đoán 3 cấu hình đóng băng trên 3 ca then chốt `C03, C10, C11` (`gazebo_diagnostic_c03_c10_c11.csv`)
- **`rx_b30_kp100_tm15` (bị loại sau chẩn đoán):** vẫn quá hẹp/gắt — gây **`TIMEOUT` ở `C11`** (`42.40 s` triệt tiêu Nav2, `20.40 s` đảo chiều!), **`SAFETY_ABORT` ở `C03`** (`wall = 1.25 s`), chỉ qua `C10` (`109.7 s`) nhờ hệ quả phụ là `8.80 s` triệt tiêu góc quay làm robot rẽ chậm lại.
- **`rx_b40_kp050_tm15`:** **`SUCCEEDED` cả `C03`** (`58.1 s`, nhanh hơn `PRED_NEW` `59.4 s`, `max |e| = 0.714`, `TVw = 0.102`, `rev = 0.00 s`) **và `C11`** (`40.6 s`, `max |e| = 0.588`, `TVw = 0.116`); bị `SAFETY_ABORT` ở `C10` (`wall = 1.25 s`, `geom = 0.00 s`).
- **`rx_b50_kp075_tm15`:** cũng `SUCCEEDED` `C03` và `C11`, nhưng `b = 0.50` quá rộng ở `C03` khiến khách trôi quá `0.70` (`max = 0.853`) và gây **`31.05 s` dừng `NAV2_EDGE_TURNING_CONFLICT_STOP`** (`t = 89.1 s`); cũng `SAFETY_ABORT` ở `C10` (`wall = 1.25 s`).

### 4.2. So sánh trực tiếp trên toàn bộ 12 kịch bản Gazebo chuẩn (`C01..C12`, seed `421`, `gazebo_12_standard_summary.csv`, `fig05`)

| Phương pháp (Gazebo `C01..C12`) | Hoàn thành | Ca thất bại | Mất FOV (`geom`) | Khuất tường (`wall`) | Dừng TB (edge stop) | Thời gian chung 8 ca (s) | `TV(ωz)/s` | `TV(vx)/s` | Triệt tiêu / Đảo chiều Nav2 TB (s) | Yaw Dev (rad/s) | P95 / Max `|e|` | `|e|≤0.50` / `>0.70` | Compute TB/Max (ms) |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `PRED_OFF` (`0.08, step`) | `83.3%` (10/12) | `C03, C11` (TIMEOUT) | `0.00 s` | **`1.00 s`** | `1.53 s` (`0.00`) | `57.20` | `0.126` | `0.047` | `14.70 / 5.66` | `0.0314` | `0.228 / 0.657` | `99.5% / 0.0%` | `0.020 / 0.102` |
| `PRED_LEGACY` | **`91.7%`** (11/12) | `C10` (ABORT wall) | `0.00 s` | `4.30 s` | `0.75 s` (`0.00`) | `58.47` | `0.178` | `0.059` | `1.70 / 0.69` | `0.0157` | `0.593 / 0.907` | `80.9% / 7.8%` | `0.091 / 0.399` |
| `PRED_NEW` `(15/50/35)` | **`91.7%`** (11/12) | `C10` (ABORT wall) | `0.00 s` | `3.50 s` | `0.65 s` (`0.00`) | `57.86` | `0.170` | `0.060` | `2.17 / 0.70` | `0.0153` | `0.592 / 0.945` | `81.5% / 6.7%` | `0.084 / 0.469` |
| **`RX_B40_KP050_TM15`** | `83.3%` (10/12) | `C08, C10` (ABORT wall) | `0.00 s` | `3.35 s` | **`0.50 s`** (`0.20`) | **`56.30`** | **`0.099`** | **`0.042`** | **`1.23 / 0.42`** | **`0.0116`** | **`0.455 / 0.714`** | **`92.8% / 0.0%`** | **`0.019 / 0.090`** |
| `RX_B50_KP075_TM15` | `83.3%` (10/12) | `C08, C10` (ABORT wall) | `0.00 s` | `2.50 s` | `3.05 s` (`31.00`) | `56.41` | `0.096` | `0.043` | `3.67 / 0.33` | `0.0122` | `0.506 / 0.853` | `80.9% / 3.0%` | `0.019 / 0.092` |

- **Lặp 3 seed (`421, 422, 423`) trên ca nhiễu & rơi khung `C12_R6_narrow_noisy_drop` (`gazebo_c12_3seed_summary.csv`):** cả 5 phương pháp đều `3/3 SUCCEEDED`; **`RX_B40_KP050_TM15`** dẫn đầu toàn diện với thời gian **`42.35 s`** (vs `44.74 s` `PRED_NEW`), dừng **`1.68 s`** (vs `2.35 s`), **`TV(ωz)/s = 0.224`** (`-40.3%` so với `PRED_NEW` `0.375` và `-45.4%` so với `PRED_OFF` `0.410`), `P95/Max |e| = 0.482 / 0.584` (vs `0.778 / 0.945` của `PRED_NEW`).

### 4.3. Tập kiểm chứng Gazebo Độc lập Chưa từng dùng để Chọn tham số (`H01..H04`, seed `421`, `gazebo_4_holdout_summary.csv`)
4 tuyến hoàn toàn rời `R1..R6`: `H01` (`food_court→baggage` ngoặt phải hẹp lệch ngang `-0.42 m`), `H02` (`gate_b3→checkin` ngoặt trái gắt `+78.1°` lách ngang), `H03` (`checkin→gate_b3` ngoặt phải khách chậm `0.22 m/s`), `H04` (`gate_b3→gate_b1` dừng 4 s + nhiễu/rơi khung):

| Phương pháp (Holdout `H01..H04`) | Hoàn thành | Ca thất bại | `geom` / `wall` (s) | Dừng TB (edge) | `TV(ωz)/s` | Triệt tiêu / Đảo chiều Nav2 TB (s) | Yaw Dev | P95 / Max `|e|` | `|e|≤0.50` / `>0.70` |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|
| `PRED_OFF` | `50.0%` (2/4) | `H01, H04` (TIMEOUT) | `0.00 / 0.00` | `4.67 s` (`0.00`) | `0.155` | `25.91 / 11.41` | `0.0376` | `0.211 / 0.455` | `100.0% / 0.0%` |
| `PRED_LEGACY` | `75.0%` (3/4) | `H03` (ABORT wall) | `0.00 / 1.20` | `1.34 s` (`0.00`) | `0.188` | `2.61 / 1.39` | `0.0163` | `0.592 / 0.916` | `89.1% / 6.0%` |
| `PRED_NEW` `(15/50/35)` | **`100.0%`** (4/4) | Không | `0.00 / 1.15` | `1.29 s` (`0.00`) | `0.205` | `2.21 / 0.82` | `0.0176` | `0.567 / 0.939` | `87.7% / 5.1%` |
| **`RX_B40_KP050_TM15`** | `75.0%` (3/4) | `H03` (ABORT wall) | `0.00 / 1.25` | `1.38 s` (`0.00`) | **`0.099`** | **`0.86 / 0.00`** | **`0.0092`** | **`0.462 / 0.660`** | **`95.7% / 0.0%`** |
| `RX_B50_KP075_TM15` | `75.0%` (3/4) | `H03` (ABORT wall) | `0.00 / 1.30` | `8.80 s` (`30.85`) | `0.096` | `8.64 / 0.09` | `0.0162` | `0.525 / 0.745` | `80.1% / 10.7%` |

### 4.4. Phân tích nguyên nhân gốc của 3 ca thất bại (`C08, C10, H03`) và hướng xử lý riêng
- **Điểm chung tuyệt đối của cả 3 ca thất bại của `RX_B40_KP050_TM15` (`C08, C10, H03`):**
  - Cả 3 đều là ca **khách đi chậm (`0.22 m/s`) khi robot rẽ cua gắt**;
  - Cả 3 đều có **`loss_geom_fov = 0.00 s`** và **`Max |e| = 0.565–0.639`** (hành khách vẫn nằm hoàn toàn trong vùng quan sát của camera sau);
  - Cả 3 đều bị **`SAFETY_ABORT_CANCELED` do khuất tường góc trong (`wall = 1.25–1.30 s`)**.
- **Nguyên nhân kỹ thuật xác minh từ mã nguồn (`velocity_guard.py:757-776`):** Cơ chế giảm tốc cua khi khách tụt lại (`corner pacing`: khi `|ω_in| > 0.10` và `d > 1.65 m` thì giảm trần `v_x` dần từ `100% → 25%`) hiện **nằm lồng bên trong nhánh `if self.limits.predictive_fov_enabled:`**. Khi tắt dự báo (`predictive_fov_enabled = False`), `RX_B40` không có `corner pacing` (chỉ bắt đầu giảm tốc từ `d = 2.00 m`) và không bị chậm cua ngoài ý muốn bởi triệt tiêu trim như `PRED_OFF`, nên robot rẽ qua góc ở tốc độ đầy đủ `0.30 m/s` trong khi khách đi chậm mới đến `1.70–1.95 m` sau góc tường → bị tường góc trong cắt tia nhìn. (`PRED_NEW` sống sót ở `C08` và `H03` chính nhờ khối `corner pacing d > 1.65 m` đó, chứ không phải nhờ chọn ứng viên dự báo FOV — bằng chứng là `PRED_NEW` vẫn bị `wall = 1.15 s` suýt abort ở `H03` và vẫn abort ở `C10`).
- **Đề xuất bước kế tiếp độc lập (chưa sửa vào mã sản phẩm):** tách cơ chế `corner pacing` theo khoảng cách (`|ω_in| > 0.10` & `d > 1.65 m`) và/hoặc giảm tốc theo LiDAR cạnh góc trong (`|ω_in| > 0.10`, thay vì `> 0.25`) thành một khối độc lập dùng được ngay cho chế độ không dự báo `RX_B40_KP050_TM15`.

---

## 5. Trả lời trực tiếp 10 Câu hỏi Kết luận (Mục 12)

1. **Backup nằm ở đâu và khôi phục thế nào?** Nhánh local `backup/predictive-fov-20261224`, tag `backup-predictive-fov-20261224` tại commit `7a4ddf77853810e998fe0a6cb5870cbdf7978e22`, và bundle độc lập `/home/thuytran/Backups/ws-predictive-fov-20261224.bundle` (`git bundle verify` = `okay`). Lệnh khôi phục ở Mục 1.2.
2. **Vùng chết `b` bao nhiêu là phù hợp?** **`b = 0.40`** là điểm cân bằng tối ưu trên cả 2D lẫn Gazebo. `b = 0.08–0.30` vẫn gây triệt tiêu lệnh quay Nav2 (`C11` TIMEOUT ở `b=0.30`), còn `b = 0.50` cho phép khách trôi quá `0.70` làm kích hoạt `31 s` dừng xung đột biên ở cả `C03` và holdout `H01`; `b = 0.60` đẩy `Max |e|` tới `0.99`.
3. **`Kp` bao nhiêu là phù hợp?** **`Kp = 0.50`** đi cặp với `b = 0.40`: tạo dốc mượt từ `0` tại `|e|=0.40` đến đúng `0.15 rad/s` tại `|e|=0.70` (đủ lực kéo trước biên mà không giật).
4. **Giới hạn hiệu chỉnh `trim_angular_max` bao nhiêu là phù hợp?** **`0.15 rad/s`**. `0.05 rad/s` quá yếu gây mất FOV (`1.05–3.30 s`) và vô hiệu hóa ngầm `NAV2_EDGE_TURNING_CONFLICT_STOP`; `0.10 rad/s` đẩy `Max |e| > 0.85`; `0.15 rad/s` đạt an toàn tương đương `0.20 rad/s` nhưng giữ dư địa `0.05 rad/s` dưới trần `max_angular_z = 0.20 rad/s`.
5. **Có cần thay đổi ngưỡng gần biên `near_edge_threshold` không?** **Không — giữ nguyên `0.70` và `near_edge_linear_scale = 0.50`.** Đổi riêng trong `VelocityGuard` không có hiệu lực do `obs["near_edge"]` từ `multi_person_tracker.py` cố định ở `0.70`, và ngay cả khi đồng bộ tăng lên `0.75/0.80` cũng làm tăng khuất tường (`0.80–2.10 s`).
6. **Quy luật vùng chết liên tục có giảm xung đột Nav2 không?** **Có, giảm rất mạnh (`CONFIRMED`):** so với `PRED_OFF` gốc (`0.08, step`), `RX_B40_KP050_TM15` giảm thời gian triệt tiêu lệnh quay Nav2 từ **`14.70 s → 1.23 s` (`-91.6%`)** trên 12 ca chuẩn và từ **`25.91 s → 0.86 s` (`-96.7%`, `0.00 s` đảo chiều)** trên 4 ca holdout, giải quyết hoàn toàn các lỗi `TIMEOUT` của `PRED_OFF` tại `C03, C11, H01, H04`.
7. **Có còn cần thuật toán dự báo FOV không?** **Không cần dự báo quỹ đạo/tập ứng viên cho bài toán giữ FOV hình học và tránh xung đột Nav2** — vì `RX_B40_KP050_TM15` đạt `0.00 s` mất FOV hình học trên toàn bộ 16 kịch bản Gazebo (`12` chuẩn + `4` holdout), êm hơn `PRED_NEW` `42–52%` về `TV(ωz)/s`, bám tâm tốt hơn (`|e|≤0.50`: `92.8–95.7%` vs `81.5–87.7%`), ít triệt tiêu Nav2 hơn và tốn `0.019 ms` vs `0.084 ms`. **Tuy nhiên, chưa nên thay thế hoàn toàn ngay nếu chưa tách `corner pacing (d > 1.65 m)` sang nhánh không dự báo**, vì hiện tại `PRED_NEW` vẫn đạt tỷ lệ hoàn thành cao hơn (`15/16 = 93.8%` vs `13/16 = 81.3%`) nhờ `corner pacing` giúp tránh khuất tường góc trong ở các ca khách đi chậm `C08` và `H03`.
8. **Phương pháp đơn giản có đánh đổi khả năng quan sát hoặc an toàn không?** Về **an toàn và FOV hình học**: **không đánh đổi xấu đi mà còn tốt hơn dự báo** (`0` va chạm, `0` vi phạm, `0.00 s` mất FOV hình học, `Max |e| = 0.660–0.714` thấp hơn hẳn `0.939–0.945` của `PRED_NEW`, `|e| > 0.70` gần `0.0%`). Đánh đổi duy nhất đo được là **tăng rủi ro khuất tường góc trong khi khách đi chậm (`C08, C10, H03`)** do thiếu `corner pacing` ngoài nhánh dự báo.
9. **Phân tách rõ kết quả 2D và Gazebo:**
   - **Mô phỏng 2D vòng kín (không phải Gazebo):** toàn bộ Giai đoạn 1 (`35` cấu hình), Giai đoạn 2 (`12` cấu hình), Giai đoạn 3 (`22` cấu hình) trên `DEV_REAL` (`18` lượt) và đối chứng `TEST_REAL` (`18` lượt).
   - **Gazebo Harmonic + Nav2 MPPI Omni thật (`airport_22_10_c7.sdf`, `ROS_DOMAIN_ID=42`):** chẩn đoán `C03/C10/C11` (`3` lượt `rx_b30`), toàn bộ `12` kịch bản chuẩn `C01..C12` + `3` seed `C12` (`28` lượt mới đối chứng trực tiếp với `42` lượt baseline từ khảo sát trước), và `4` kịch bản holdout độc lập `H01..H04` × `5` phương pháp (`20` lượt).
10. **Hạn chế chưa kiểm chứng trên robot thật (`NOT TESTED` trên phần cứng):** (i) chưa chạy với camera Astra S + YOLO Pose CUDA thật (nhiễu phát hiện khung xương, che khuất bán phần, độ trễ pipeline thật); (ii) chưa kiểm chứng tương tác của `b=0.40` với độ trễ cơ cấu truyền động bánh mecanum và trượt sàn thực tế; (iii) chưa thử phản xạ tự nhiên của người thật khi đi vòng qua góc tường (khách ảo dừng sau góc `1.35 m` khi robot dừng); (iv) chưa tích hợp và kiểm chứng riêng khối `corner pacing` không dự báo cho các ca khách đi chậm `C08, C10, H03`.

---

## 6. Danh mục Đầu ra & Trạng thái Git (`CONFIRMED`)
- **7 cặp biểu đồ PDF vector + PNG trong `figures/`:** `fig01_trim_laws_comparison`, `fig02_stage1_heatmap_b_kp`, `fig03_stage2_trim_angular_max`, `fig04_stage3_near_edge_coupling`, `fig05_gazebo_methods_comparison`, `fig06_timeseries_c03_c10_c11`, `fig07_trajectories_22c7_map`.
- **Trạng thái Git:** đang trên nhánh `experiment/reactive-fov-deadband`, `master` giữ nguyên ở `7a4ddf77853810e998fe0a6cb5870cbdf7978e22`, `0` file mã sản phẩm bị sửa, 3 thư mục khảo sát trước nguyên vẹn, chưa xóa mã dự báo, chưa commit và chưa push.
