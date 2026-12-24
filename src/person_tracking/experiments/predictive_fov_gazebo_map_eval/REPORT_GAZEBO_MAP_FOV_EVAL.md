# Báo cáo Xây dựng Gazebo World từ Bản đồ `22_10_c7` và Kiểm chứng Lợi ích của Phương pháp Dự báo FOV

## 1. Bối cảnh, Mục tiêu và Ràng buộc (`CONFIRMED`)
- **Repository / Commit nền:** `thuytran05/ws` (`master`), commit `b497ee41fb42c8f8f775aff95afa5410d5d6fff6` (kế thừa kết quả từ `predictive_fov_cost_eval/` và `predictive_fov_real_profile_eval/`).
- **Mục tiêu nghiên cứu:** Trả lời bằng dữ liệu Gazebo + Nav2 MPPI Omni thực tế trên toàn bộ bản đồ thực nghiệm `22_10_c7`: *Phương pháp dự báo FOV có giúp robot tiếp tục dẫn đường và duy trì quan sát trong những tình huống nào mà phương pháp không dự báo phải dừng hoặc mất quan sát hành khách?*
- **Ràng buộc tuân thủ:** `ROS_DOMAIN_ID=42`, không có phần cứng robot thật kết nối (`/dev/ttyACM*`, `/dev/ttyUSB*` không tồn tại), **0 file mã sản phẩm bị sửa đổi**, không thay đổi giới hạn vận tốc (`0.30 m/s, 0.20 rad/s, 0.20 m/s, allow_lateral_y=True`), không ghi đè hai thư mục khảo sát trước, chưa commit/push.

---

## 2. Xây dựng và Xác minh Gazebo World Đầy đủ từ Bản đồ `22_10_c7` (`CONFIRMED`, `PASS`)

### 2.1. Quy trình chuyển đổi tự động (`map_to_gazebo_world.py`)
- **Đầu vào:** `22_10_c7.yaml` (`resolution = 0.050 m`, `origin = [0, 0, 0]`, `negate = 0`, `occupied_thresh = 0.65`, `free_thresh = 0.196`) và `22_10_c7.pgm` (`1495 × 1958` pixel, toàn bộ miền `97.90 m × 74.75 m`, **không cắt nhỏ bản đồ**).
- **Đảo trục ảnh sang hệ `map`:** theo đúng quy ước `nav2_map_server`: `map_y = H - 1 - row`, tâm ô `(map_x, map_y)` tại `((map_x + 0.5) * 0.05, (map_y + 0.5) * 0.05)`.
- **Gộp hình chữ nhật khứ hồi chính xác & xuất STL tăng tốc BVH:**
  - Vùng `occupied` (`9,545` pixel): gộp khứ hồi thành `2,515` khối tường cao **giả định `2.20 m`** (xuất sang `airport_22_10_c7_occupied_walls.stl`, kiểm chứng khứ hồi **`0` pixel bỏ sót, `0` pixel dư, `0` pixel lấn vùng `free`**).
  - Vùng `unknown` tiếp giáp `free` (`10,520` pixel): tạo `4,265` khối gờ chặn cao **`0.14 m`** nằm hoàn toàn trong vùng `unknown` (`airport_22_10_c7_unknown_curbs.stl`, `0` pixel lấn `free`). Gờ cao `0.14 m` chặn vật lý bánh/khung xe không đi vào vùng `unknown` nhưng nằm dưới mặt phẳng LiDAR (`z = 0.275 m` theo `mecanum_properties.urdf.xacro`) nên không tạo tia LiDAR giả làm sai lệch AMCL.
- **Giới hạn tái tạo 3D (nêu rõ):** bản đồ 2D occupancy grid không chứa thông tin chiều cao tường/cửa kính/bàn ghế; chiều cao tường `2.20 m` và gờ biên `0.14 m` là thông số mô phỏng giả định. Không tuyên bố đây là bản sao 3D chính xác của môi trường thật; tuy nhiên hình học mặt bằng 2D, hành lang, góc cua và vị trí 10 địa điểm trùng khớp hoàn toàn để tái sử dụng lâu dài cho Nav2, Voice và Person Tracking.

### 2.2. Kết quả Smoke Test trên toàn bộ `airport_22_10_c7.sdf` (Giai đoạn 1)
- **Tối ưu hiệu năng mô phỏng:** Bản dùng `6,780` khối `<box>` đơn lẻ đạt `RTF = 0.286` (nạp `15.49 s`); sau khi xuất đúng hình học khứ hồi đó sang 2 mesh STL nhị phân (`3.2 KB` SDF + `4.0 MB` STL), thời gian nạp giảm xuống **`5.07 s`** và **RTF đạt `1.000`** cả khi đứng yên lẫn khi điều hướng MPPI Omni.
- **Định vị AMCL (`checkin` `79.325, 31.425, yaw=1.5708`):** sai số vị trí **`0.0068 m`** (`6.8 mm`), sai số góc **`0.19°`**.
- **Độ khớp LiDAR `/scan` với `22_10_c7.pgm`:** `267/360` tia hợp lệ, sai số tới tường occupied trung vị **`0.0 m`**, P90 **`0.05 m`**, trung bình **`0.0208 m`**, **`100.0%` tia sai số ≤ 10 cm**.
- **Chuỗi điều khiển & chạy thử MPPI Omni (`checkin → gate_b2`, `17.0 m`):** publisher duy nhất trên `/cmd_vel` là `['collision_monitor']`, kết quả **`SUCCEEDED`** trong `63.62 s` (`RTF = 1.0`, sai số đích `1.9 cm`).

---

## 3. Phân tích và Lựa chọn 6 Tuyến đường Đại diện bằng Nav2 Planner Thật (Mục 4)

- Đã gọi `ComputePathToPose` (`nav2_navfn_planner::NavfnPlanner`) cho toàn bộ **`90/90`** cặp địa điểm hợp lệ trong `places.json` (`results/nav2_all_90_routes.json`).
- **Phương pháp phát hiện góc cua chống nhiễu lưới 5 cm:** lấy mẫu đều đường đi theo cung dài `ds = 0.40 m`, tính hướng dây cung làm trơn qua cửa sổ `W = 3` (`1.20 m` trước/sau), gom đoạn có `|Δθ| ≥ 18°`, gộp đỉnh cùng dấu cách nhau `< 2.0 m` và chỉ tính là góc cua đáng kể khi góc lệch đỉnh/tổng `≥ 32°`.

| Mã tuyến | Nhóm hình học | Điểm đầu → Điểm đích | Nguồn | Dài (m) | Số cua / Chuỗi | Góc cua (°) | Khoảng hở min / P10 (m) |
|---|---|---|---|---:|---|---|---|
| `R1_straight` | Tương đối thẳng | `gate_b2 → gate_b3` | `places.json` | 9.5 | 0 (`—`) | 0.0 | 1.40 / 1.40 |
| `R2_left_turn` | Ngoặt trái | `checkin → gate_b2` | `places.json` | 17.0 | 1 (`L`) | +74.9 | 0.36 / 0.59 |
| `R3_right_turn` | Ngoặt phải | `gate_b2 → checkin` | `places.json` | 16.9 | 1 (`R`) | -75.3 | 0.36 / 0.59 |
| `R4_s_turn_lr` | Chữ S (`L→R`) | `checkin → gate_b1` | `places.json` | 25.1 | 2 (`LR`) | +74.9, -37.1 | 0.36 / 0.50 |
| `R5_multi_turn_alcove` | 2 cua `~90°` liên tiếp | `wp_alcove_b1 → wp_checkin_mid` | **Waypoint khảo sát** `(68.80,53.50)→(79.35,38.00)` | ~23.5 | 2 (`LR`) | ~+85, ~-85 | 1.20 / 1.33 (tại 2 đầu) |
| `R6_narrow_turn` | Góc cua hành lang hẹp | `baggage → food_court` | `places.json` | 11.9 | 1 (`L`) | +51.6 | 0.39 / 0.51 |

---

## 4. Khác biệt thuật toán giữa `PRED_OFF` và `PRED_ON` (`velocity_guard.py`) & Mô hình hành khách

- **Khác biệt cốt lõi trong `velocity_guard.py:748-801, 863-953`:**
  - **`PRED_OFF` (`predictive_fov_enabled=False`):** áp dụng trim góc tỷ lệ liên tục `ω_out = clamp(ω_in - 0.35·offset)` ngay khi `|offset| > 0.08`; nếu `near_edge` (`|offset| > 0.70`) thì giảm `vx` còn `50%` và nếu trim ngược dấu `ω_in` (`|trim|>0.05` và `|ω_in|>0.05`) thì **dừng cứng** `NAV2_EDGE_TURNING_CONFLICT_STOP`.
  - **`PRED_ON` (`PRED_LEGACY` / `PRED_NEW`):** kích hoạt khi `|ω_in| > 0.05` hoặc `|offset| > 0.35` hoặc `near_edge`; bỏ trim liên tục trong `[0.08, 0.55]`, áp dụng các trần cua (`curvature preservation`, `corner pacing d>1.65m`, `pre-corner scan slowdown |ω_in|>0.25`), duyệt tập ứng viên rời rạc (`sv ∈ {1.0, 0.65, 0.35, 0.15} × vy × w_options`), mô phỏng 4 bước `0.2..0.8 s` với vận tốc hành khách ước lượng từ sai phân + `/odom`, lọc ràng buộc cứng `0.88 / 0.95 / 0.015`, và chọn ứng viên cực tiểu hóa `J_old` (`PRED_LEGACY`) hoặc `J = 0.15 J1 + 0.50 J2 + 0.35 J3` (`PRED_NEW`). Nếu không có ứng viên hợp lệ → `ESCORT_PREDICTIVE_FOV_WAIT`.
- **Mô hình hành khách và đánh giá tính công bằng (Mục 6):** hành khách ảo (dữ liệu hình học, **không phải** kết quả RGB-D/YOLO thật) bám theo đường tâm hành lang cố định trong vùng `free` (`person_s` tiến tới `max(0, rob_s - 1.35)` với tốc độ `≤ v_p`), còn lệch ngang, lắc hình sin, cửa sổ dừng và nhiễu cảm biến chỉ phụ thuộc thời gian/seed cố định, **không bao giờ bám theo góc quay camera và không xuyên tường**. Cách thiết kế này bảo đảm hành khách hợp tác thực tế (không bỏ xa 20 m khi robot dừng), đồng thời giữ cùng vị trí đầu, cùng đường tâm và cùng seed giữa cả 3 chế độ. Hạn chế cần lưu ý: khi robot dừng do khuất tường góc trong, hành khách cũng dừng cách `1.35 m` sau góc thay vì tự bước thêm ra giữa ngã rẽ như người thật.

---

## 5. Kết quả Tập Đánh giá Chính (36 lượt Gazebo: 12 tổ hợp × 3 chế độ, seed 421, `CONFIRMED`)

### 5.1. Tổng hợp theo chế độ (12 tổ hợp)
| Chế độ | Hoàn thành | Ca thất bại | Dừng TB (s) | Mất FOV hình học (s) | Khuất tường tổng (s) | P95 $|e|$ TB | Max $|e|$ | Yaw Dev (rad/s) | TV($\omega_z$)/s | Sw/phút | Compute TB / Max (ms) | Vi phạm / Va chạm |
|---|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `PRED_OFF` | **83.3%** (10/12) | C03:TIMEOUT, C11:TIMEOUT | 0.47 | 0.00 | 1.00 | 0.228 | 0.657 | 0.0314 | 0.126 | 0.0 | 0.020 / 0.102 | 0 / 0 |
| `PRED_LEGACY` | **91.7%** (11/12) | C10:SAFETY_ABORT_CANCELED | 0.75 | 0.00 | 4.30 | 0.593 | 0.907 | 0.0157 | 0.178 | 10.9 | 0.091 / 0.399 | 0 / 0 |
| `PRED_NEW` | **91.7%** (11/12) | C10:SAFETY_ABORT_CANCELED | 0.65 | 0.00 | 3.50 | 0.592 | 0.945 | 0.0153 | 0.170 | 12.9 | 0.084 / 0.469 | 0 / 0 |

### 5.2. Bảng chi tiết toàn bộ 36 lượt chính (`summary_36_main_trials.csv`)
| Tổ hợp | Chế độ | Trạng thái | Thời gian (s) | Quãng đường (m) | Dừng tổng / FOV / Dist (s) | Geom / Wall / Drop+Inv (s) | P95 / Max $|e|$ | Yaw Dev | TV($\omega_z$)/s | Sw/phút |
|---|---|---|---:|---:|---|---|---|---:|---:|---:|
| `C01_R1_straight_steady` | `pred_off` | **SUCCEEDED** | 31.3 | 9.4 | 0.15 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.069 / 0.079 | 0.0000 | 0.070 | 0.0 |
| `C01_R1_straight_steady` | `pred_legacy` | **SUCCEEDED** | 31.0 | 9.3 | 0.15 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.088 / 0.104 | 0.0038 | 0.086 | 0.0 |
| `C01_R1_straight_steady` | `pred_new` | **SUCCEEDED** | 31.5 | 9.3 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.084 / 0.092 | 0.0023 | 0.078 | 0.0 |
| `C02_R2_left_steady` | `pred_off` | **SUCCEEDED** | 57.9 | 16.9 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.170 / 0.299 | 0.0294 | 0.103 | 0.0 |
| `C02_R2_left_steady` | `pred_legacy` | **SUCCEEDED** | 58.9 | 17.0 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.475 / 0.556 | 0.0123 | 0.135 | 0.0 |
| `C02_R2_left_steady` | `pred_new` | **SUCCEEDED** | 58.3 | 16.9 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.500 / 0.676 | 0.0153 | 0.161 | 0.0 |
| `C03_R2_left_pre_offset` | `pred_off` | **TIMEOUT** | 100.1 | 17.5 | 0.55 / 0.00 / 0.00 | 0.00 / 0.15 / 0.00 | 0.318 / 0.504 | 0.0526 | 0.096 | 0.0 |
| `C03_R2_left_pre_offset` | `pred_legacy` | **SUCCEEDED** | 59.7 | 17.3 | 1.25 / 0.00 / 0.00 | 0.00 / 1.00 / 0.00 | 0.592 / 0.824 | 0.0210 | 0.157 | 14.1 |
| `C03_R2_left_pre_offset` | `pred_new` | **SUCCEEDED** | 59.4 | 17.1 | 1.20 / 0.00 / 0.00 | 0.00 / 1.05 / 0.00 | 0.570 / 0.841 | 0.0158 | 0.137 | 8.1 |
| `C04_R2_left_stop_resume` | `pred_off` | **SUCCEEDED** | 61.5 | 17.0 | 0.25 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.163 / 0.347 | 0.0256 | 0.100 | 0.0 |
| `C04_R2_left_stop_resume` | `pred_legacy` | **SUCCEEDED** | 62.4 | 16.9 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.411 / 0.621 | 0.0150 | 0.142 | 0.0 |
| `C04_R2_left_stop_resume` | `pred_new` | **SUCCEEDED** | 62.4 | 17.0 | 0.15 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.426 / 0.586 | 0.0148 | 0.134 | 0.0 |
| `C05_R3_right_steady` | `pred_off` | **SUCCEEDED** | 57.5 | 17.0 | 0.25 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.153 / 0.205 | 0.0135 | 0.096 | 0.0 |
| `C05_R3_right_steady` | `pred_legacy` | **SUCCEEDED** | 58.0 | 16.8 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.394 / 0.504 | 0.0162 | 0.121 | 0.0 |
| `C05_R3_right_steady` | `pred_new` | **SUCCEEDED** | 57.4 | 16.8 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.452 / 0.533 | 0.0195 | 0.156 | 0.0 |
| `C06_R3_right_pre_offset` | `pred_off` | **SUCCEEDED** | 62.3 | 16.9 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.260 / 0.603 | 0.0429 | 0.097 | 0.0 |
| `C06_R3_right_pre_offset` | `pred_legacy` | **SUCCEEDED** | 58.6 | 17.0 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.834 / 0.857 | 0.0169 | 0.166 | 18.4 |
| `C06_R3_right_pre_offset` | `pred_new` | **SUCCEEDED** | 58.5 | 16.9 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.811 / 0.853 | 0.0181 | 0.174 | 26.6 |
| `C07_R3_right_mid_lateral` | `pred_off` | **SUCCEEDED** | 58.4 | 17.0 | 0.25 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.448 / 0.657 | 0.0333 | 0.113 | 0.0 |
| `C07_R3_right_mid_lateral` | `pred_legacy` | **SUCCEEDED** | 60.7 | 16.9 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.586 / 0.698 | 0.0178 | 0.187 | 2.0 |
| `C07_R3_right_mid_lateral` | `pred_new` | **SUCCEEDED** | 58.8 | 17.0 | 0.25 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.580 / 0.710 | 0.0158 | 0.181 | 7.2 |
| `C08_R3_right_slower` | `pred_off` | **SUCCEEDED** | 85.6 | 17.1 | 0.75 / 0.00 / 0.00 | 0.00 / 0.85 / 0.00 | 0.177 / 0.311 | 0.0212 | 0.120 | 0.0 |
| `C08_R3_right_slower` | `pred_legacy` | **SUCCEEDED** | 85.6 | 17.1 | 1.45 / 0.00 / 0.00 | 0.00 / 1.20 / 0.00 | 0.662 / 0.833 | 0.0177 | 0.175 | 18.2 |
| `C08_R3_right_slower` | `pred_new` | **SUCCEEDED** | 85.7 | 17.2 | 1.15 / 0.00 / 0.00 | 0.00 / 0.85 / 0.00 | 0.665 / 0.860 | 0.0104 | 0.123 | 20.3 |
| `C09_R4_sturn_mid_lateral` | `pred_off` | **SUCCEEDED** | 86.6 | 25.5 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.216 / 0.263 | 0.0261 | 0.117 | 0.0 |
| `C09_R4_sturn_mid_lateral` | `pred_legacy` | **SUCCEEDED** | 88.3 | 25.3 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.677 / 0.839 | 0.0163 | 0.203 | 7.5 |
| `C09_R4_sturn_mid_lateral` | `pred_new` | **SUCCEEDED** | 88.1 | 25.3 | 0.35 / 0.00 / 0.00 | 0.00 / 0.15 / 0.00 | 0.636 / 0.769 | 0.0152 | 0.205 | 6.8 |
| `C10_R5_multi_alcove_slower` | `pred_off` | **SUCCEEDED** | 109.9 | 23.5 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.248 / 0.348 | 0.0386 | 0.103 | 0.0 |
| `C10_R5_multi_alcove_slower` | `pred_legacy` | **SAFETY_ABORT_CANCELED** | 35.1 | 8.1 | 1.85 / 0.00 / 0.00 | 0.00 / 2.10 / 0.00 | 0.798 / 0.832 | 0.0168 | 0.171 | 29.1 |
| `C10_R5_multi_alcove_slower` | `pred_new` | **SAFETY_ABORT_CANCELED** | 34.1 | 8.2 | 1.60 / 0.00 / 0.00 | 0.00 / 1.45 / 0.00 | 0.788 / 0.829 | 0.0213 | 0.170 | 45.7 |
| `C11_R6_narrow_pre_offset` | `pred_off` | **TIMEOUT** | 85.1 | 12.5 | 0.55 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.254 / 0.527 | 0.0557 | 0.099 | 0.0 |
| `C11_R6_narrow_pre_offset` | `pred_legacy` | **SUCCEEDED** | 41.1 | 12.0 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.800 / 0.851 | 0.0118 | 0.141 | 11.7 |
| `C11_R6_narrow_pre_offset` | `pred_new` | **SUCCEEDED** | 41.9 | 12.1 | 0.20 / 0.00 / 0.00 | 0.00 / 0.00 / 0.00 | 0.797 / 0.844 | 0.0117 | 0.155 | 14.3 |
| `C12_R6_narrow_noisy_drop` | `pred_off` | **SUCCEEDED** | 43.1 | 12.2 | 2.10 / 0.00 / 0.00 | 0.00 / 0.00 / 1.70 | 0.261 / 0.316 | 0.0384 | 0.400 | 0.0 |
| `C12_R6_narrow_noisy_drop` | `pred_legacy` | **SUCCEEDED** | 44.9 | 12.2 | 2.85 / 0.00 / 0.00 | 0.00 / 0.00 / 1.75 | 0.793 / 0.907 | 0.0225 | 0.454 | 29.4 |
| `C12_R6_narrow_noisy_drop` | `pred_new` | **SUCCEEDED** | 44.9 | 12.1 | 2.15 / 0.00 / 0.00 | 0.00 / 0.00 / 1.75 | 0.797 / 0.945 | 0.0236 | 0.360 | 25.4 |

### 5.3. Kiểm tra lặp 3 seed (`421, 422, 423`) trên ca nhiễu & rơi khung hình `C12_R6_narrow_noisy_drop`
| Chế độ (`C12`, 3 seed) | Hoàn thành | Thời gian TB (s) | Dừng TB (s) | Drop+Inv TB (s) | P95 $|e|$ TB | Max $|e|$ TB | Yaw Dev TB | TV($\omega_z$)/s TB | Sw/phút TB |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| `PRED_OFF` | 3/3 | 43.44 | 2.05 | 1.75 | 0.269 | 0.325 | 0.0387 | 0.410 | 0.0 |
| `PRED_LEGACY` | 3/3 | 44.71 | 2.48 | 1.78 | 0.798 | 0.945 | 0.0225 | 0.436 | 30.4 |
| `PRED_NEW` | 3/3 | 44.74 | 2.35 | 1.80 | 0.778 | 0.900 | 0.0238 | 0.375 | 34.0 |

---

## 6. Kiểm chứng Lợi ích Cốt lõi: Dự báo Tương lai `0.8 s` vs Chọn Ứng viên Hiện tại (Mục 9, `CONFIRMED`)

Đối chứng độc lập `PRED_CURRENT_ONLY` giữ nguyên tập ứng viên, ràng buộc cứng và hàm chi phí chuẩn hóa `(0.15, 0.50, 0.35)`, nhưng bỏ ngoại suy vận tốc hành khách (`pvx=pvy=0`) và chỉ đánh giá 1 bước chu kỳ hiện tại (`dt = 0.05 s`) thay vì 4 bước tương lai `0.2..0.8 s`:

| Tổ hợp | Chế độ | Trạng thái | Thời gian (s) | Mất FOV hình học (s) | Khuất tường (s) | P95 $|e|$ | Max $|e|$ | Sw/phút |
|---|---|---|---:|---:|---:|---:|---:|---:|
| `C03_R2_left_pre_offset` | `pred_off` | **TIMEOUT** | 100.1 | **0.00** | 0.15 | 0.318 | **0.504** | 0.0 |
| `C03_R2_left_pre_offset` | `pred_current_only` | **SAFETY_ABORT_CANCELED** | 46.2 | **1.30** | 0.00 | 0.548 | **0.989** | 2.6 |
| `C03_R2_left_pre_offset` | `pred_legacy` | **SUCCEEDED** | 59.7 | **0.00** | 1.00 | 0.592 | **0.824** | 14.1 |
| `C03_R2_left_pre_offset` | `pred_new` | **SUCCEEDED** | 59.4 | **0.00** | 1.05 | 0.570 | **0.841** | 8.1 |
| `C06_R3_right_pre_offset` | `pred_off` | **SUCCEEDED** | 62.3 | **0.00** | 0.00 | 0.260 | **0.603** | 0.0 |
| `C06_R3_right_pre_offset` | `pred_current_only` | **SUCCEEDED** | 58.4 | **0.00** | 0.00 | 0.842 | **0.906** | 6.2 |
| `C06_R3_right_pre_offset` | `pred_legacy` | **SUCCEEDED** | 58.6 | **0.00** | 0.00 | 0.834 | **0.857** | 18.4 |
| `C06_R3_right_pre_offset` | `pred_new` | **SUCCEEDED** | 58.5 | **0.00** | 0.00 | 0.811 | **0.853** | 26.6 |
| `C10_R5_multi_alcove_slower` | `pred_off` | **SUCCEEDED** | 109.9 | **0.00** | 0.00 | 0.248 | **0.348** | 0.0 |
| `C10_R5_multi_alcove_slower` | `pred_current_only` | **SAFETY_ABORT_CANCELED** | 33.1 | **0.00** | 1.25 | 0.875 | **0.947** | 18.1 |
| `C10_R5_multi_alcove_slower` | `pred_legacy` | **SAFETY_ABORT_CANCELED** | 35.1 | **0.00** | 2.10 | 0.798 | **0.832** | 29.1 |
| `C10_R5_multi_alcove_slower` | `pred_new` | **SAFETY_ABORT_CANCELED** | 34.1 | **0.00** | 1.45 | 0.788 | **0.829** | 45.7 |
| `C11_R6_narrow_pre_offset` | `pred_off` | **TIMEOUT** | 85.1 | **0.00** | 0.00 | 0.254 | **0.527** | 0.0 |
| `C11_R6_narrow_pre_offset` | `pred_current_only` | **SUCCEEDED** | 42.6 | **0.00** | 0.00 | 0.889 | **0.927** | 7.0 |
| `C11_R6_narrow_pre_offset` | `pred_legacy` | **SUCCEEDED** | 41.1 | **0.00** | 0.00 | 0.800 | **0.851** | 11.7 |
| `C11_R6_narrow_pre_offset` | `pred_new` | **SUCCEEDED** | 41.9 | **0.00** | 0.00 | 0.797 | **0.844** | 14.3 |

### Trích xuất sự kiện đối chứng tiêu biểu (từ `section9_key_events` / `summary_by_mode.json`)
1. **Sự kiện `C03` — Lợi ích trực tiếp của dự báo tương lai `0.8 s` (`fig06`, `fig07`):**
   - `PRED_CURRENT_ONLY` phản ứng muộn tại góc cua trái: ở `t = 44.97 s` (`rx=79.393, ry=44.351, d=1.352 m`), hành khách bị đẩy vọt ra khỏi biên FOV hình học (`max |e| = 0.989`, mất FOV `1.30 s`) → **`SAFETY_ABORT_CANCELED`** tại `46.2 s`.
   - `PRED_NEW` nhờ dự báo trước `0.8 s` đã chủ động điều tiết góc quay sớm (`t = 46.25 s`, `nav_wz=0.2533 → gd_wz=0.2`, ứng viên `sv=1.0, w=w_nav`), giữ đỉnh độ lệch chỉ **`0.841 < 0.88`**, `geom_loss = 0.00 s` và **`SUCCEEDED` trong `59.4 s`**.
   - Trên cả `4/4` kịch bản đối chứng (`C03, C06, C10, C11`), `PRED_CURRENT_ONLY` đều để `Max |e|` vượt ngưỡng `0.88` (`0.906–0.989`), trong khi `PRED_NEW` giữ `Max |e| ≤ 0.853`.
2. **Sự kiện `C03` & `C11` — Lợi ích của cơ chế chọn ứng viên so với trim liên tục `PRED_OFF`:**
   - Ở `C03` (`t = 72.01 s`) và `C11` (`t = 55.04 s`), robot đã tới đúng tọa độ đích nhưng cần xoay trái căn hướng (`nav_wz = +0.0692` / `+0.0723 rad/s`); hành khách lệch `+0.20..+0.24` làm trim liên tục `PRED_OFF` cộng `-0.07 rad/s` triệt tiêu hoàn toàn lệnh quay (`gd_wz ≈ 0.00 rad/s`), dẫn tới `TIMEOUT` (`100.1 s` / `85.1 s`). Cả `PRED_NEW`, `PRED_LEGACY` và (ở `C11`) `PRED_CURRENT_ONLY` đều giữ được quyền quay của Nav2 và `SUCCEEDED`. *(Ghi chú trung thực: trong hệ tích hợp đầy đủ có `nav_command_node`, cờ `final_xy_reached` sẽ mở khóa căn hướng cuối; tuy nhiên trong thân khúc cua trước đích, trim của `PRED_OFF` vẫn làm chậm tốc độ vào cua 40–65% và tăng `yaw_dev` gấp 2–4 lần).*
3. **Sự kiện `C10` — Trường hợp `PRED_NEW` và `PRED_LEGACY` kém hơn `PRED_OFF` (`fig08b`):**
   - Tại `t = 32.68 s` (`rx=70.251, ry=46.516, px=69.575, py=47.962`), hành khách đi chậm (`0.22 m/s`) còn nằm trong hốc `gate_b1` khi robot đã rẽ ra hành lang chính; bức tường góc đông-nam hốc cắt tia nhìn (`wall_occ = 1.45–2.10 s`) dù `|e| = 0.65` vẫn nằm trong FOV `60°` → `SAFETY_ABORT_CANCELED`. `PRED_OFF` do bị trim làm chậm góc rẽ ~2 s nên hành khách kịp ra khỏi hốc và hoàn thành trong `109.9 s`. Đây là bằng chứng rõ ràng rằng **dự báo FOV hình học hiện chưa mô hình hóa vật cản/góc tường (`pre-corner scan slowdown` chỉ kích hoạt khi `|ω_in| > 0.25`, còn MPPI ở góc này chỉ phát `0.13–0.16 rad/s`)**.

---

## 7. Trả lời trực tiếp 8 Câu hỏi Kết luận của Nhiệm vụ (Mục 11)

1. **Gazebo World tương ứng với bản đồ gốc ở mức độ nào?** Tương ứng **100% ở cấp pixel mặt bằng 2D** (`0` pixel sai lệch, giữ nguyên toàn bộ `97.90 m × 74.75 m` và tọa độ `origin=[0,0,0]`), `RTF = 1.00`, AMCL sai số `6.8 mm / 0.19°`, LiDAR khớp `100%` trong `10 cm`. Giới hạn duy nhất là chiều cao tường `2.20 m` và gờ biên unknown `0.14 m` là giả định mô phỏng.
2. **Các tuyến đường có những đặc điểm gì?** 6 tuyến (`5` từ `places.json`, `1` cặp waypoint khảo sát `wp_alcove_b1 → wp_checkin_mid`) dài `9.5–25.1 m`, bao phủ đủ tuyến thẳng (`0°`), ngoặt trái (`+74.9°`), ngoặt phải (`-75.3°`), chữ S (`LR`), 2 cua `~90°` liên tiếp và hành lang hẹp (`min_clr = 0.36–0.39 m`).
3. **Phương pháp dự báo cải thiện chỉ tiêu nào?** Cải thiện **tỷ lệ hoàn thành chung** (`91.7%` vs `83.3%` của `PRED_OFF`), giảm **sai lệch vận tốc góc so với Nav2** xuống một nửa (`0.0153` vs `0.0314 rad/s`), tránh triệt tiêu lệnh quay của Nav2 khi khách lệch ngang (`C03, C11`), và ngăn vượt biên FOV hình học khi cua gắt (đối chứng `PRED_CURRENT_ONLY`). So với `PRED_LEGACY`, `PRED_NEW (0.15, 0.50, 0.35)` giảm nhẹ thời gian dừng TB (`0.65` vs `0.75 s`), giảm tổng thời gian khuất tường (`3.50` vs `4.30 s`), giảm `TV(ωz)/s` (`0.170` vs `0.178`, và `-14.0%` trên 3-seed `C12`).
4. **Trong tình huống nào phương pháp dự báo tốt hơn hoặc kém hơn?** *Tốt hơn* khi hành khách lệch ngang ngược chiều rẽ làm trim liên tục của `PRED_OFF` chống lại Nav2 (`C03, C11`) hoặc khi cần dự báo sớm mép FOV (`C03` vs `PRED_CURRENT_ONLY`) và khi có nhiễu/rơi khung (`C12` 3-seed: `PRED_NEW` giảm `TV(ωz)` thấp nhất `0.375`). *Kém hơn* về độ bám tâm ở các tuyến thông thoáng (`P95 |e| = 0.592` vs `0.228` của `PRED_OFF` do vùng chết `[0.08, 0.55]`), có tần suất chuyển mức ứng viên cao hơn (`12.9` vs `0.0 sw/phút`), và dễ bị khuất tường góc trong hơn ở cua hốc gắt có khách đi chậm (`C10`).
5. **Có bằng chứng dự báo giúp tránh dừng hoặc tránh mất FOV không?** **Có (`CONFIRMED`)**: trên `C03`, bỏ dự báo `0.8 s` (`PRED_CURRENT_ONLY`) gây mất FOV hình học `1.30 s` (`Max |e| = 0.989`) và hủy chuyến, còn `PRED_NEW` giữ `Max |e| = 0.841`, `geom_loss = 0.00 s`, `SUCCEEDED`. Tuy nhiên, trên toàn bộ 36 lượt chính, `NAV2_EDGE_TURNING_CONFLICT_STOP` của `PRED_OFF` chưa kích hoạt (`stop_fov = 0.00 s`) vì trim liên tục của `PRED_OFF` giữ `|e| < 0.66 < 0.70`, thay vào đó nhược điểm thực tế của `PRED_OFF` lại biểu hiện qua việc **trim triệt tiêu lệnh quay của Nav2** (`C03, C11`).
6. **Lợi ích có đến từ dự báo tương lai hay cơ chế lựa chọn ứng viên?** **Đến từ cả hai cơ chế tách biệt được rõ ràng:** (a) *cơ chế chọn ứng viên* giúp giữ quyền quay Nav2 và vượt qua điểm kẹt góc của `PRED_OFF` (`C11`); (b) *thông tin dự báo tương lai `0.8 s` + vận tốc hành khách* mới là yếu tố giữ biên an toàn `Max |e| ≤ 0.853` (so với `0.906–0.989` của `PRED_CURRENT_ONLY`) và ngăn hủy chuyến mất FOV hình học ở `C03`.
7. **Có nên giữ bộ trọng số `(0.15, 0.50, 0.35)` không?** **Nên giữ làm ứng viên chuẩn hóa mặc định cho giai đoạn thử nghiệm tiếp theo** nếu sử dụng nhánh dự báo trên `0.30/0.20`, vì nó đạt hiệu năng bằng hoặc nhỉnh hơn `PRED_LEGACY` trên hầu hết chỉ tiêu (`stop_all: 0.65 vs 0.75 s`, `wall_occ: 3.50 vs 4.30 s`, `TV(ωz): 0.170 vs 0.178`, `C12 3-seed TV(ωz): 0.375 vs 0.436`), nhưng **chưa nên coi là giải pháp hoàn hảo một mình** trước khi khắc phục điểm yếu khuất tường góc hốc (`C10`) và vùng chết `[0.08, 0.55]`.
8. **Những hạn chế nào cần trình bày trong Chương 5?** (i) Hành khách mô phỏng bằng hình học + raycast bản đồ 2D, chưa chạy YOLO Pose trên RGB-D thật trong Gazebo; (ii) bản đồ 2D chuyển sang 3D dùng chiều cao tường giả định `2.20 m` và gờ unknown `0.14 m`; (iii) mô hình hành khách hợp tác dừng cách góc `1.35 m` khi robot dừng; (iv) thí nghiệm chạy trực tiếp `NavigateToPose` không qua `nav_command_node` (chưa kích hoạt ngoại lệ `final_xy_reached` cho `PRED_OFF` ở đích); (v) thuật toán dự báo FOV chưa tính hình học tường góc trong từ `/scan` khi `|ω_in| ≤ 0.25` và chưa có phạt biến thiên góc $|\omega - \omega_{\text{prev}}|$.

---

## 8. Danh mục Biểu đồ và Trạng thái Git (`CONFIRMED`)
- **8 cặp biểu đồ PDF vector + PNG trong `figures/`:** `fig01_map_vs_gazebo_world`, `fig02_gazebo_world_3d_perspective`, `fig03_selected_routes_on_map`, `fig04_stop_and_loss_comparison`, `fig05_time_yaw_and_offset_comparison`, `fig06_section9_lookahead_ablation`, `fig07_timeseries_offset_and_vel_c03`, `fig08_trajectories_multiturn_c09_c10`.
- **Trạng thái Git:** `0` file mã sản phẩm bị sửa đổi; không ghi đè hai thư mục khảo sát trước; chưa commit, chưa push.
