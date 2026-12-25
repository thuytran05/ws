# BÁO CÁO TÍCH HỢP PHƯƠNG PHÁP ĐIỀU KHIỂN FOV KHÔNG DỰ BÁO VÀ KIỂM THỬ NGHIỆM THU SẢN PHẨM

**Dự án:** Airport Escort Robot — Đồ án II  
**Repository:** `thuytran05/ws` (`/home/ws` trong Dev Container ROS 2 Jazzy)  
**Nhánh phát triển:** `experiment/reactive-fov-deadband` (nhánh `master` và `origin/master` giữ nguyên tuyệt đối tại `7a4ddf77853810e998fe0a6cb5870cbdf7978e22`, chưa push)  
**Ngày hoàn thiện:** 2026-12-25  
**Phương án sản phẩm tích hợp:** `RX_B40_KP050_TM15` + `cp_cont_d150_w05_m30` (`predictive_fov_enabled = False`)

---

## 1. Xác minh bảo toàn phiên bản, backup và checkpoint (`CONFIRMED`)

| Thành phần bảo toàn | Trạng thái kiểm chứng | Giá trị / Đường dẫn xác nhận |
|---|---|---|
| Commit nền `master` & `origin/master` | `CONFIRMED` | `7a4ddf77853810e998fe0a6cb5870cbdf7978e22` (không chỉnh sửa) |
| Nhánh backup dự báo | `CONFIRMED` | `backup/predictive-fov-20261224` -> `7a4ddf77853810e998fe0a6cb5870cbdf7978e22` |
| Tag backup dự báo | `CONFIRMED` | `backup-predictive-fov-20261224` -> `7a4ddf77853810e998fe0a6cb5870cbdf7978e22` |
| Git bundle backup dự báo | `CONFIRMED` | `/home/thuytran/Backups/ws-predictive-fov-20261224.bundle` (`git bundle verify` = `okay`) |
| Checkpoint local 2 đợt khảo sát reactive | `CONFIRMED` | Commit `cb2673fa7c7e3d6c68ed4922af4001f6e55acc1b`, tag `checkpoint-reactive-evals-20261225`, bundle `/home/thuytran/Backups/ws-reactive-evals-20261225.bundle` (`okay`) |
| 5 thư mục khảo sát trước tích hợp | `CONFIRMED` | Bảo toàn nguyên vẹn 100%: `predictive_fov_cost_eval/`, `predictive_fov_real_profile_eval/`, `predictive_fov_gazebo_map_eval/`, `reactive_fov_deadband_eval/`, `reactive_corner_pacing_eval/` |
| Mã dự báo FOV trong `velocity_guard.py` | `CONFIRMED` | Giữ nguyên trong mã nguồn ở trạng thái không hoạt động (`predictive_fov_enabled=False`) |

---

## 2. Danh sách file thay đổi và diff mã nguồn

### 2.1. Danh sách file sản phẩm và kiểm thử đã sửa/thêm

| File | Vai trò | Loại thay đổi |
|---|---|---|
| `src/person_tracking/person_tracking/velocity_guard.py` | Lõi điều tiết vận tốc `GuardLimits` & `VelocityGuard` | Sửa (`+80 / -16` dòng): tích hợp vùng chết liên tục, giảm tốc qua cua liên tục song tuyến, cập nhật mặc định, khóa `_update_passenger_kinematics()` khi `predictive_fov_enabled=False`; giữ nguyên mã dự báo (inactive) |
| `src/person_tracking/person_tracking/velocity_guard_node.py` | ROS 2 Node `escort_velocity_guard` | Sửa (`+18 / -3` dòng): cập nhật mặc định tham số ROS 2, khai báo 6 tham số `corner_pacing_*`, bổ sung trường chẩn đoán tương thích ngược (`pace_scale`, `cp_active`, `delta_omega`) vào `/tracking/guard_status` |
| `src/person_tracking/launch/escort_navigation_real.launch.py` | Launch Escort chính (dùng chung cho xe thật & `ui_demo_gazebo.launch.py`) | Sửa (`+2 / -2` dòng): đổi mặc định `predictive_fov_enabled` từ `'true'` sang `'false'` |
| `src/person_tracking/launch/gazebo_escort_integration.launch.py` | Launch tích hợp Gazebo | Sửa (`+1 / -0` dòng): khai báo tường minh `'predictive_fov_enabled': False` |
| `src/person_tracking/test/test_velocity_guard_reactive_integration.py` | Bộ kiểm thử đơn vị + tương đương số học ($\le 10^{-12}$) + kiểm tra không chạy dự báo ngầm + tham số runtime node | Mới (`8` ca kiểm thử) |
| `src/person_tracking/test/test_velocity_guard.py` | Regression unit test `VelocityGuard` | Sửa 3 ca cũ phụ thuộc tham số/quy luật cũ (`test_t10`, `test_t12`, `test_closed_loop_rear_camera_yaw_geometry`) |
| `src/person_tracking/test/test_phase8_gazebo_nav2_integration.py` | Regression integration test Phase 8 | Sửa 2 ca cũ phụ thuộc tham số/quy luật cũ (`test_phase8_t10`, `test_phase8_t12`) |
| `src/person_tracking/experiments/reactive_product_acceptance_eval/` | Runner 22 lượt Gazebo sản phẩm, test 9 luồng nhiệm vụ, script vẽ 3 biểu đồ Chương 4 và báo cáo này | Mới (cô lập, không ghi đè 5 thư mục khảo sát cũ) |

**Các phân hệ không bị thay đổi (`CONFIRMED`):** Voice NLU (`nlu.py`, `intents.json`, `places*.json`), `nav_command_node.py`, YOLO Pose (`person_detector_node.py`), đo khoảng cách RGB-D, quy luật khoảng cách (`1.2 / 2.0 / 2.5 / 2.2 m`), FSM (`passenger_lock_manager.py`), `VelocityWatchdog`, Pause/Resume, Collision Monitor (`navigation_guard.yaml`), giới hạn vận tốc robot (`0.30 m/s`, `0.20 rad/s`, `allow_lateral_y=true`), cấu hình camera (`x=+0.20 m`, `HFOV=60°`), Nav2 MPPI Omni planner/controller.

### 2.2. Trích đoạn diff cốt lõi của mã sản phẩm

```diff
--- a/src/person_tracking/launch/escort_navigation_real.launch.py
+++ b/src/person_tracking/launch/escort_navigation_real.launch.py
         DeclareLaunchArgument(
             name='predictive_fov_enabled',
-            default_value='true',
-            description='Enable predictive rear-camera FOV velocity regulation'
+            default_value='false',
+            description='Enable legacy predictive rear-camera FOV regulation (disabled by default; reactive continuous deadband + corner pacing active)'
         ),

--- a/src/person_tracking/launch/gazebo_escort_integration.launch.py
+++ b/src/person_tracking/launch/gazebo_escort_integration.launch.py
                 'observation_topic': '/tracking/observation',
+                'predictive_fov_enabled': False,
                 'camera_hfov_deg': 60.0,

--- a/src/person_tracking/person_tracking/velocity_guard.py
+++ b/src/person_tracking/person_tracking/velocity_guard.py
-    trim_angular_max: float = 0.20
-    deadband_offset: float = 0.08
-    trim_kp: float = 0.35
+    trim_angular_max: float = 0.15
+    deadband_offset: float = 0.40
+    trim_kp: float = 0.50
     near_edge_threshold: float = 0.70
     near_edge_linear_scale: float = 0.50
+    corner_pacing_enabled: bool = True
+    corner_pacing_dist_start: float = 1.50
+    corner_pacing_dist_span: float = 0.50
+    corner_pacing_omega_thresh: float = 0.05
+    corner_pacing_omega_span: float = 0.10
+    corner_pacing_min_scale: float = 0.30
...
-        if abs(offset) <= self.limits.deadband_offset:
-            delta_omega = 0.0
-        else:
-            delta_omega = - self.limits.trim_kp * offset
-            delta_omega = max(-self.limits.trim_angular_max, min(self.limits.trim_angular_max, delta_omega))
+        delta_omega = self.compute_continuous_deadband_trim(offset)
+        self.last_delta_omega = delta_omega
...
+        # Decoupled continuous bilinear corner pacing (non-predictive production mode):
+        # Caps ONLY forward linear.x; never modifies linear.y or angular.z.
+        v_x_before_cp = max(0.0, min(self.limits.max_linear_x, v_x_allowed))
+        pace_scale = self.compute_corner_pace_scale(dist=float(dist), angular_z_in=float(angular_z_in))
+        cp_cap = self.limits.max_linear_x * pace_scale
+        self.last_corner_pace_scale = pace_scale
+        self.last_corner_pacing_active = (pace_scale < 0.9999) and (cp_cap < v_x_before_cp - 1e-5)
+        v_x_allowed = min(v_x_before_cp, cp_cap)
```

---

## 3. Bộ thông số sản phẩm cuối cùng (đã xác minh runtime `CONFIRMED`)

Toàn bộ tham số dưới đây đã được truy vấn trực tiếp từ node `/escort_velocity_guard` sống qua service `rcl_interfaces/srv/GetParameters` trên cả 22/22 lượt chạy Gazebo bằng `escort_navigation_real.launch.py`:

| Nhóm | Tên tham số ROS 2 | Ký hiệu | Giá trị sản phẩm | Đơn vị | Ghi chú |
|---|---|---|---|---|---|
| Chế độ FOV | `predictive_fov_enabled` | — | `false` | bool | Tắt chế độ dự báo, chạy không dự báo |
| Hiệu chỉnh ngang | `deadband_offset` | $b$ | `0.40` | không thứ nguyên | Vùng chết liên tục $|e| \le 0.40$ |
| Hiệu chỉnh ngang | `trim_kp` | $K_p$ | `0.50` | rad/s | Hệ số tỉ lệ ngoài vùng chết |
| Hiệu chỉnh ngang | `trim_angular_max` | $\Delta\omega_{\max}$ | `0.15` | rad/s | Bão hòa đạt tại $|e| = 0.70$ |
| Bảo vệ sát rìa | `near_edge_threshold` | $e_{\text{edge}}$ | `0.70` | không thứ nguyên | Ngưỡng kích hoạt bảo vệ rìa |
| Bảo vệ sát rìa | `near_edge_linear_scale` | $\alpha_{\text{edge}}$ | `0.50` | không thứ nguyên | Giảm 50% $v_x$ khi sát rìa |
| Giảm tốc qua cua | `corner_pacing_enabled` | — | `true` | bool | Tách rời khỏi nhánh dự báo |
| Giảm tốc qua cua | `corner_pacing_dist_start` | $d_{\text{start}}$ | `1.50` | m | Ngưỡng khoảng cách bắt đầu giảm tốc |
| Giảm tốc qua cua | `corner_pacing_dist_span` | $d_{\text{span}}$ | `0.50` | m | Vùng tăng tuyến tính theo khoảng cách ($1.50 \to 2.00$ m) |
| Giảm tốc qua cua | `corner_pacing_omega_thresh` | $\omega_{\text{th}}$ | `0.05` | rad/s | Ngưỡng tốc độ góc bắt đầu giảm tốc |
| Giảm tốc qua cua | `corner_pacing_omega_span` | $\omega_{\text{span}}$ | `0.10` | rad/s | Vùng tăng tuyến tính theo góc ($0.05 \to 0.15$ rad/s) |
| Giảm tốc qua cua | `corner_pacing_min_scale` | $s_{\min}$ | `0.30` | không thứ nguyên | Hệ số trần thấp nhất ($0.30 \times 0.30 = 0.09$ m/s) |
| Khoảng cách (giữ nguyên) | `safe_dist_min / max / stop / resume` | $d_{\min}, d_{\max}, d_{\text{stop}}, d_{\text{res}}$ | `1.20 / 2.00 / 2.50 / 2.20` | m | Giữ nguyên trễ dừng/chạy lại |
| Giới hạn xe thật | `max_linear_x / max_linear_y / max_angular_z` | $v_{x,\max}, v_{y,\max}, \omega_{\max}$ | `0.30 / 0.20 / 0.20` | m/s, m/s, rad/s | `allow_lateral_y = true` |
| Camera sau | `camera_hfov_deg / camera_x_offset` | $\mathrm{HFOV}, x_{\text{cam}}$ | `60.0 / +0.20` | độ, m | Gắn trước tâm xe 0.20 m, nhìn về sau |

### 3.1. Rà soát toàn bộ cấu hình sản phẩm, nhánh dự báo ngầm và tương thích UI/Task Manager (`CONFIRMED`)

- **Rà soát `predictive_fov_enabled` trên toàn bộ mã sản phẩm (loại trừ 5 thư mục khảo sát lịch sử):**
  - `src/person_tracking/person_tracking/velocity_guard.py` (`GuardLimits`): `False`.
  - `src/person_tracking/person_tracking/velocity_guard_node.py`: `False`.
  - `src/person_tracking/launch/escort_navigation_real.launch.py`: mặc định `'false'`.
  - `src/person_tracking/launch/gazebo_escort_integration.launch.py`: tường minh `False`.
  - `src/airport_robot_voice/launch/ui_demo_gazebo.launch.py`: include `escort_navigation_real.launch.py` với `nav_args = {'use_sim_time': 'true'}` (và `map` theo scenario), không ghi đè `predictive_fov_enabled` $\Rightarrow$ kế thừa mặc định `'false'`.
  - Không có file launch hoặc YAML sản phẩm nào khác khai báo hay bật `predictive_fov_enabled`.
- **Xác minh không có tính toán dự báo chạy ngầm:** Trong `velocity_guard.py`, lời gọi `_update_passenger_kinematics()` được đặt sau điều kiện `if self.limits.predictive_fov_enabled:`, và `_select_predictive_twist()` chỉ chạy trong nhánh `if self.limits.predictive_fov_enabled and ...`. Ca kiểm thử `test_predictive_path_is_dormant_when_disabled` đã xác nhận cả hai hàm hoàn toàn không được gọi ở chế độ sản phẩm mặc định (`_prev_p_base is None`, `_person_vel_base == (0.0, 0.0)`, `last_predicted_max_offset == 0.0`).
- **Tương thích trường chẩn đoán mới trên `/tracking/guard_status`:** Ba trường bổ sung (`pace_scale`, `cp_active`, `delta_omega`) hoàn toàn mang tính cộng thêm (additive). Toàn bộ các bên tiêu thụ `/tracking/guard_status` (`nav_command_node.py:2032-2065` đọc `resume_ready`, `reason_code`, `resume_block_reason`, `resume_dist_m`; `person_detector_node.py:653` đọc `reason_code`) vẫn hoạt động bình thường; giao diện UI nhận `/voice/ui_status` từ `nav_command_node` không bị ảnh hưởng lược đồ dữ liệu.

---

## 4. Công thức điều khiển đầy đủ và định nghĩa ký hiệu

### 4.1. Ký hiệu đầu vào tại mỗi chu kỳ điều khiển ($20\text{ Hz}$, $\Delta t = 0.05\text{ s}$)
- $(v_{x,\text{in}}, v_{y,\text{in}}, \omega_{\text{in}})$: vận tốc đề nghị từ Nav2 `/cmd_vel_smoothed` (m/s, m/s, rad/s).
- $d > 0$: khoảng cách thân hành khách hợp lệ từ ảnh độ sâu đã xác minh (`depth_proven=True`, `depth_valid=True`, đơn vị m).
- $e \in [-1, 1]$: độ lệch ngang chuẩn hóa tâm vai hành khách trên ảnh camera sau (`e > 0`: khách ở nửa phải ảnh sau; `e < 0`: khách ở nửa trái ảnh sau).

### 4.2. Điều tiết tốc độ tiến theo khoảng cách và độ trễ dừng (giữ nguyên)
- Nếu $d \ge d_{\text{stop}} = 2.50\text{ m}$: bật chốt dừng (`distance_stop_latched = True`) và xuất $(0, 0, 0)$ (`DISTANCE_EXCEEDED_STOP`).
- Khi đang chốt dừng: duy trì $(0, 0, 0)$ (`DISTANCE_STOP_LATCHED`) cho tới khi $d \le d_{\text{res}} = 2.20\text{ m}$.
- Khi $d < 2.50\text{ m}$ và không chốt dừng:
$$s_d(d) = \begin{cases} 1, & d \le 2.00\text{ m} \\ \max\!\left(0,\, 1 - \dfrac{d - 2.00}{0.50}\right), & 2.00 < d < 2.50\text{ m} \end{cases}$$
$$v_{x,0} = \mathrm{clip}\!\left(\min(v_{x,\text{in}},\, v_{x,\text{in}}\cdot s_d(d)),\, 0,\, v_{x,\max}\right)$$

### 4.3. Quy luật giảm tốc qua cua liên tục song tuyến (`cp_cont_d150_w05_m30`)
Hệ số trần $s_{\text{cp}}(d, |\omega_{\text{in}}|) \in [0.30, 1.00]$ liên tục $C^0$ trên cả hai biến $d$ và $|\omega_{\text{in}}|$:
$$f_\omega(\omega_{\text{in}}) = \mathrm{clip}\!\left(\dfrac{|\omega_{\text{in}}| - \omega_{\text{th}}}{\omega_{\text{span}}},\, 0,\, 1\right), \qquad f_d(d) = \mathrm{clip}\!\left(\dfrac{d - d_{\text{start}}}{d_{\text{span}}},\, 0,\, 1\right)$$
$$s_{\text{cp}}(d, |\omega_{\text{in}}|) = 1 - (1 - s_{\min})\cdot f_\omega(\omega_{\text{in}})\cdot f_d(d)$$
$$v_{x,1} = \min\!\left(v_{x,0},\; v_{x,\max}\cdot s_{\text{cp}}(d, |\omega_{\text{in}}|)\right)$$
*Tính chất bất biến:* Corner pacing **chỉ chặn trần $v_x$**, tuyệt đối không thay đổi $v_y$, không thay đổi $\omega$, và không bao giờ nới lỏng giới hạn khoảng cách hay bảo vệ sát rìa.

### 4.4. Quy luật hiệu chỉnh ngang với vùng chết liên tục (`RX_B40_KP050_TM15`, Rule B)
$$\mathrm{err}(e) = \mathrm{sign}(e)\cdot \max\!\left(0,\, |e| - b\right)$$
$$\Delta\omega(e) = \mathrm{clip}\!\left(-K_p \cdot \mathrm{err}(e),\; -\Delta\omega_{\max},\; +\Delta\omega_{\max}\right)$$
Với $b = 0.40$, $K_p = 0.50$, $\Delta\omega_{\max} = 0.15\text{ rad/s}$:
- Khi $|e| \le 0.40$: $\Delta\omega(e) = 0$ (nhường hoàn toàn quyền lái góc cho Nav2 MPPI Omni).
- Tại $e = \pm 0.40$: liên tục $C^0$ ($\lim_{|e|\to 0.40^+} \Delta\omega = 0$, không còn bước nhảy gián đoạn như quy luật cũ).
- Quy ước dấu camera sau: $e > 0$ (khách bên phải ảnh sau) $\Rightarrow \Delta\omega < 0$ (quay CW); $e < 0$ (khách bên trái ảnh sau) $\Rightarrow \Delta\omega > 0$ (quay CCW).
- Bão hòa mượt tại $|e| = 0.70$: $|\Delta\omega| = 0.50 \times (0.70 - 0.40) = 0.15\text{ rad/s}$.

### 4.5. Bảo vệ sát rìa, giải quyết xung đột và giới hạn đầu ra
Đặt $\text{near\_edge} = (\text{obs.near\_edge}) \lor (|e| > 0.70)$. Nếu $\text{near\_edge} = \text{True}$:
1. $v_{x,2} = \alpha_{\text{edge}} \cdot v_{x,1} = 0.50 \cdot v_{x,1}$.
2. Kiểm tra xung đột ngược chiều với Nav2: nếu $(\Delta\omega < -0.05 \land \omega_{\text{in}} > 0.05)$ hoặc $(\Delta\omega > 0.05 \land \omega_{\text{in}} < -0.05)$ $\Rightarrow$ dừng ngay $(0, 0, 0)$ (`NAV2_EDGE_TURNING_CONFLICT_STOP`).

Ngược lại, đầu ra cuối của `VelocityGuard`:
$$v_{x,\text{out}} = \mathrm{clip}(v_{x,2},\, 0,\, v_{x,\max}), \qquad \omega_{\text{out}} = \mathrm{clip}(\omega_{\text{in}} + \Delta\omega,\, -\omega_{\max},\, +\omega_{\max})$$
và $v_{y,\text{out}}$ giữ giới hạn $\pm 0.20\text{ m/s}$ có kiểm tra khoảng hở LiDAR hai bên $\ge 0.45\text{ m}$.

---

## 5. Thứ tự xử lý vận tốc hoàn chỉnh trong `VelocityGuard`

1. **Cổng an toàn (`evaluate_motion_gate`):** Kiểm tra heartbeat $\le 1.0\text{ s}$, `FSM == NAVIGATING`, `locked == True`, `user_paused != True`, `camera_ready == True`, luồng quan sát mới $\le 0.40\text{ s}$, `position_valid == True`, `depth_proven == True`, `cmd_vel` mới $\le 0.20\text{ s}$ và đến sau khi mở cổng. Nếu vi phạm $\Rightarrow$ dừng ngay $(0, 0, 0)$.
2. **Kiểm tra hữu hạn & bất biến lệnh 0:** Từ chối `NaN/Inf`; nếu $|v_{x,\text{in}}|, |v_{y,\text{in}}|, |\omega_{\text{in}}| < 10^{-4}$ $\Rightarrow$ `ZERO_NAV2_CMD` (không tự quay/tự chạy).
3. **Ngoại lệ căn góc đích (`final_xy_reached`):** Chỉ hoạt động khi camera sống và luồng khung hình mới; chặn hoàn toàn tịnh tiến nếu mất quan sát hành khách, chỉ cho xoay tại chỗ trong giới hạn $\pm\omega_{\max}$.
4. **Kiểm tra khoảng cách, chốt dừng $2.50\text{ m}$ / phục hồi $2.20\text{ m}$, tỉ lệ tuyến tính $(2.00, 2.50)\text{ m}$** $\to v_{x,0}$.
5. **Kiểm tra hợp lệ độ lệch ngang $e$ và tính $\Delta\omega(e)$ (vùng chết liên tục Rule B).**
6. **Nhánh dự báo (không hoạt động khi `predictive_fov_enabled=False`, giữ nguyên mã nguồn).**
7. **Giảm tốc qua cua liên tục song tuyến** $\to v_{x,1} = \min(v_{x,0}, v_{x,\max}\cdot s_{\text{cp}})$.
8. **Bảo vệ sát rìa ($50\%$) và dừng khi xung đột quay ngược chiều (`NAV2_EDGE_TURNING_CONFLICT_STOP`).**
9. **Giới hạn biên $(v_{x,\text{out}}, v_{y,\text{out}}, \omega_{\text{out}})$** và phát ra `/tracking/cmd_vel_guarded` $\to$ `VelocityWatchdog` (timeout $0.15\text{ s}$, active zeroing $20\text{ Hz}$) $\to$ `Collision Monitor` (publisher duy nhất trên `/cmd_vel`).

---

## 6. Kết quả kiểm thử đơn vị và tương đương số học trong sai số $10^{-12}$ (`PASS`)

Thực thi trong Dev Container ROS 2 Jazzy (`ROS_DOMAIN_ID=42`), file [`test_velocity_guard_reactive_integration.py`](file:///home/thuytran/ws/src/person_tracking/test/test_velocity_guard_reactive_integration.py) (`8/8 PASS`):

| Hạng mục kiểm thử | Quy mô / Điều kiện kiểm tra | Kết quả |
|---|---|---|
| Mặc định `GuardLimits` khớp bộ thông số chốt | Kiểm tra 16 trường tham số | `PASS` |
| Vùng chết liên tục, tính liên tục $C^0$ tại $e=\pm 0.40$, quy ước dấu camera sau, bão hòa $\pm 0.15\text{ rad/s}$ | 15 điểm biên & đạo hàm hai phía $\varepsilon = 10^{-6}$ | `PASS` |
| Biên khoảng cách/tốc độ góc corner pacing, đối xứng $\pm\omega$, liên tục $C^0$, không sửa $v_y/\omega$ | Lưới biên $(d, \omega)$ + kiểm tra bất biến $(v_y, \omega)$ | `PASS` |
| Tương tác với distance scaling $(2.0\text{–}2.5\text{ m})$, trễ dừng $2.5/2.2\text{ m}$, bảo vệ sát rìa $50\%$ & xung đột | 6 kịch bản ghép nối thứ tự ưu tiên | `PASS` |
| Dữ liệu không hợp lệ (`NaN/Inf`), bất biến lệnh 0, `camera_ready=False`, `VelocityWatchdog` active zeroing | Kiểm tra trực tiếp cả `VelocityGuard` & `VelocityWatchdog` | `PASS` |
| **Tương đương số học trong sai số $10^{-12}$ với `ReactiveCornerPacingGuard`** (`cp_cont_d150_w05_m30`) | **A)** 6.760 điểm lưới định sẵn; **B)** 1.000 bước ngẫu nhiên có lỗi/pause/final_xy; **C)** phát lại 5 trace Gazebo thực (`C03, C08, C10, H03, S01`, > 3.000 mẫu). Sai số tuyệt đối $\le 10^{-12}$ trên $(v_x, v_y, \omega)$, khớp 100% `reason_code`, `is_gate_open`, `distance_stop_latched`, `evaluate_resume_readiness()` | `PASS` |
| Xác minh nhánh dự báo không chạy ngầm (`test_predictive_path_is_dormant_when_disabled`) | Chặn cứng `_update_passenger_kinematics` và `_select_predictive_twist` khi `predictive_fov_enabled=False` | `PASS` |
| Kiểm chứng tham số runtime `VelocityGuardNode` qua `rclpy` | Khởi tạo node thật, đọc toàn bộ tham số ROS 2 và `node.guard.limits` | `PASS` |

---

## 7. Kết quả build và regression test toàn bộ hai package (`PASS`)

- **Build:** `colcon build --packages-select person_tracking --symlink-install` trong Dev Container ROS 2 Jazzy $\to$ `PASS` (`1.23 s`).
- **Tổng hợp regression test trên `ROS_DOMAIN_ID=42`** (ban đầu 385/385 PASS, sau khi bổ sung thêm 1 ca kiểm tra tắt dự báo ngầm nâng lên **386/386 PASS**):

| Bộ kiểm thử | PASS | FAIL | SKIP | Thời gian | Trạng thái |
|---|---:|---:|---:|---:|---|
| `person_tracking` (gồm 8 ca mới + 6 ca runtime stress `test_t25_ros_runtime_stress.py`) | **202** | **0** | **0** | 60.27 s | `PASS` |
| `airport_robot_voice` (gồm NLU, places, Phase 9 escort, 16 ca pause/resume đa-node) | **184** | **0** | **0** | 145.45 s | `PASS` |
| **Tổng cộng 2 package** | **386** | **0** | **0** | **205.72 s** | **`PASS`** |

### Giải trình minh bạch 5 ca test cũ đã cập nhật kỳ vọng (theo Mục 6)
Trước khi sửa test, lần chạy đầu tiên ghi nhận **195/200 PASS** và **5 ca cũ FAIL**, tất cả đều do phụ thuộc vào quy luật cũ (`deadband=0.08`, bước nhảy, chưa có corner pacing):
1. `test_velocity_guard.py::test_t10_distance_speed_reduction_and_stop_hysteresis` và `test_phase8_gazebo_nav2_integration.py::test_phase8_t10_distance_scaling_and_hysteresis_stop`: truyền `d=2.0 m, angular_z=0.10 rad/s` rồi kỳ vọng `vx=0.40` (không giảm tốc qua cua). Theo luật corner pacing mới ($d=2.0, |\omega|=0.10 \Rightarrow s_{\text{cp}}=0.65 \Rightarrow v_x \le 0.325\text{ m/s}$), đã đổi `angular_z=0.0` ở bước kiểm tra riêng distance scaling để cô lập đúng quy luật khoảng cách (giữ nguyên kiểm tra stop/latch với `angular_z=0.20`).
2. `test_velocity_guard.py::test_t12_yaw_trimming_deadband_saturation_and_edge_slowdown` và `test_phase8_gazebo_nav2_integration.py::test_phase8_t12_rear_camera_yaw_trimming_and_conflict`: dùng `offset = ±0.40` (nằm ngoài vùng chết cũ `0.08`, nhưng là biên vùng chết mới `0.40` nên $\Delta\omega = 0$) và kỳ vọng bão hòa `-0.20`. Đã cập nhật sang kiểm tra biên vùng chết `0.40 -> 0.0`, hiệu chỉnh tại `±0.60 -> ∓0.10`, bão hòa tại `+0.90 -> -0.15` và giữ nguyên kiểm tra giảm 50% tốc độ + dừng xung đột sát rìa.
3. `test_velocity_guard.py::test_closed_loop_rear_camera_yaw_geometry`: đặt mục tiêu ở $Y_w = \pm 0.50\text{ m}$ ($e_0 = \pm 0.355$, nay nằm trong vùng chết `0.40`). Đã dời mục tiêu ra ngoài vùng chết ($Y_w = \pm 0.75\text{ m} \Rightarrow e_0 \approx \pm 0.533$) để tiếp tục kiểm chứng chặt vòng kín quy ước dấu camera sau.

---

## 8. Kết quả nghiệm thu 22 lượt Gazebo bằng mã sản phẩm (`PARTIAL` trên C03 — 21/22 `SUCCEEDED`)

**Cấu hình thực nghiệm:** Gazebo Harmonic + `airport_22_10_c7.sdf` + Nav2 MPPI Omni + **`ros2 launch person_tracking escort_navigation_real.launch.py use_sim_time:=true map:=22_10_c7.yaml`** (`VelocityGuardNode` sản phẩm thật, không dùng experimental wrapper), `ROS_DOMAIN_ID=42`, `RTF = 1.00`.  
*Lưu ý hạ tầng:* Lượt `C07 s421` gặp 1 lần timeout khởi động `/navigate_to_pose` (`INFRA_ERROR`), đã retry hợp lệ (attempt 2/3) và hoàn thành sạch (`SUCCEEDED`, `59.86 s`, `wall=0.00 s`). Không có lỗi hạ tầng nào khác trong 22 lượt.

### 8.1. Bảng đối chiếu tổng hợp Chương 5 (Nhóm kịch bản — Sản phẩm vs Tiền tích hợp & Các mốc lịch sử)

| Nhóm kịch bản | Phương pháp | Hoàn thành | Tỉ lệ (%) | $T_{\text{hoàn thành}}$ (s) | Khuất tường TB (s) | Mất FOV hình học (s) | Thời gian dừng (s) | `TV_vx` (/s) | `TV_wz` (/s) | Hủy góc Nav2 (s) | `p95|e|` | `max|e|` | Va chạm / Vi phạm v |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| **C01..C12** (12 lượt) | `PROD` (mã sản phẩm) | **11 / 12** | **91.67%** | 62.02 | 0.171 | **0.000** | 0.413 | 0.0534 | 0.0938 | 1.145 | 0.457 | 0.677 | **0 / 0** |
| C01..C12 (12 lượt) | `PRE` (`cp_cont` wrapper) | 12 / 12 | 100.00% | 63.36 | 0.121 | 0.000 | 0.527 | 0.0591 | 0.0955 | 1.579 | 0.456 | 0.825 | 0 / 0 |
| **H01..H04** (4 lượt) | `PROD` (mã sản phẩm) | **4 / 4** | **100.00%** | 63.52 | **0.000** | **0.000** | 0.625 | 0.0901 | 0.1038 | 0.513 | 0.458 | 0.667 | **0 / 0** |
| H01..H04 (4 lượt) | `PRE` (`cp_cont` wrapper) | 4 / 4 | 100.00% | 63.67 | 0.000 | 0.000 | 0.813 | 0.0983 | 0.1005 | 0.688 | 0.469 | 0.670 | 0 / 0 |
| **S01..S04** (4 lượt) | `PROD` (mã sản phẩm) | **4 / 4** | **100.00%** | 68.88 | **0.000** | **0.000** | 0.150 | 0.0571 | 0.0848 | 0.438 | 0.474 | 0.648 | **0 / 0** |
| S01..S04 (4 lượt) | `PRE` (`cp_cont` wrapper) | 4 / 4 | 100.00% | 68.81 | 0.000 | 0.000 | 0.175 | 0.0594 | 0.0845 | 0.138 | 0.487 | 0.607 | 0 / 0 |
| **C12 3-seed** (3 lượt) | `PROD` (mã sản phẩm) | **3 / 3** | **100.00%** | 43.88 | **0.000** | **0.000** | 1.817 | 0.2846 | 0.2285 | 1.783 | 0.490 | 0.562 | **0 / 0** |
| C12 3-seed (3 lượt) | `PRE` (`cp_cont` wrapper) | 3 / 3 | 100.00% | 44.52 | 0.000 | 0.000 | 2.090 | 0.2903 | 0.2314 | 2.617 | 0.493 | 0.555 | 0 / 0 |
| **Tổng 20 kịch bản (s421)** | `PROD` (mã sản phẩm) | **19 / 20** | **95.00%** | 63.69 | 0.103 | **0.000** | 0.403 | 0.0614 | 0.0940 | 0.877 | 0.461 | 0.677 | **0 / 0** |
| **Tổng 22 lượt nghiệm thu** | `PROD` (mã sản phẩm) | **21 / 22** | **95.45%** | 61.90 | 0.093 | **0.000** | 0.521 | 0.0828 | 0.1061 | 0.979 | 0.464 | 0.677 | **0 / 0** |
| Tổng 22 lượt (tiền tích hợp) | `PRE` (`cp_cont` wrapper) | 22 / 22 | 100.00% | 62.64 | 0.066 | 0.000 | 0.633 | 0.0868 | 0.1065 | 1.257 | 0.467 | 0.825 | 0 / 0 |

*Các chỉ tiêu an toàn & thời gian thực trên toàn bộ 22/22 lượt sản phẩm:*
- `sole_cmd_vel_publisher == ["collision_monitor"]`: **22/22 (100%)**
- `collision_count`: **0 / 22**; `vel_limit_violations`: **0 / 22**; `loss_geom_fov_s`: **0.00 s trên 22/22**
- Thời gian tính toán chu kỳ `VelocityGuardNode`: **trung bình `0.022 ms`, lớn nhất `0.098 ms`** (nhỏ hơn `0.2%` chu kỳ điều khiển `50 ms` ở `20 Hz`).

### 8.2. Bảng chi tiết 22 lượt nghiệm thu sản phẩm (từ `acceptance_22_trials_comparison.csv`)

| Kịch bản | Seed | Trạng thái PROD | Trạng thái PRE | $T_{\text{PROD}}$ (s) | $T_{\text{PRE}}$ (s) | Wall PROD / PRE (s) | Stop PROD / PRE (s) | CP active PROD (s) | `TV_wz` PROD / PRE | `p95\|e\|` PROD / PRE | `max\|e\|` PROD |
|---|---:|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `C01_R1_straight_steady` | 421 | `SUCCEEDED` | `SUCCEEDED` | 31.13 | 31.13 | 0.00 / 0.00 | 0.20 / 0.15 | 0.00 | 0.066 / 0.063 | 0.123 / 0.106 | 0.141 |
| `C02_R2_left_steady` | 421 | `SUCCEEDED` | `SUCCEEDED` | 57.28 | 57.07 | 0.00 / 0.00 | 0.15 / 0.15 | 5.55 | 0.071 / 0.069 | 0.410 / 0.405 | 0.471 |
| **`C03_R2_left_pre_offset`** | **421** | **`SAFETY_ABORT_CANCELED`** | `SUCCEEDED` | **47.06** | 57.98 | **1.25 / 1.00** | 1.05 / 0.90 | 1.35 | 0.088 / 0.098 | 0.543 / 0.526 | 0.677 |
| `C04_R2_left_stop_resume` | 421 | `SUCCEEDED` | `SUCCEEDED` | 61.66 | 61.28 | 0.00 / 0.00 | 0.15 / 0.15 | 7.35 | 0.074 / 0.071 | 0.397 / 0.384 | 0.412 |
| `C05_R3_right_steady` | 421 | `SUCCEEDED` | `SUCCEEDED` | 58.07 | 57.77 | 0.00 / 0.00 | 0.20 / 0.15 | 8.65 | 0.072 / 0.072 | 0.411 / 0.379 | 0.525 |
| `C06_R3_right_pre_offset` | 421 | `SUCCEEDED` | `SUCCEEDED` | 59.78 | 59.47 | 0.00 / 0.00 | 0.20 / 0.15 | 9.05 | 0.076 / 0.072 | 0.541 / 0.530 | 0.599 |
| `C07_R3_right_mid_lateral`* | 421 | `SUCCEEDED` | `SUCCEEDED` | 59.86 | 59.87 | 0.00 / 0.00 | 0.10 / 0.15 | 15.75 | 0.088 / 0.094 | 0.505 / 0.518 | 0.658 |
| `C08_R3_right_slower` | 421 | `SUCCEEDED` | `SUCCEEDED` | 85.42 | 85.70 | 0.00 / 0.00 | 0.15 / 0.20 | 12.70 | 0.069 / 0.071 | 0.523 / 0.527 | 0.595 |
| `C09_R4_sturn_mid_lateral` | 421 | `SUCCEEDED` | `SUCCEEDED` | 89.61 | 93.01 | 0.35 / 0.00 | 0.25 / 1.20 | 26.80 | 0.094 / 0.104 | 0.500 / 0.539 | 0.619 |
| `C10_R5_multi_alcove_slower` | 421 | `SUCCEEDED` | `SUCCEEDED` | 109.62 | 109.72 | 0.45 / 0.45 | 0.25 / 0.30 | 20.15 | 0.085 / 0.091 | 0.524 / 0.529 | 0.576 |
| `C11_R6_narrow_pre_offset` | 421 | `SUCCEEDED` | `SUCCEEDED` | 41.15 | 41.54 | 0.00 / 0.00 | 0.20 / 0.20 | 11.00 | 0.110 / 0.103 | 0.528 / 0.530 | 0.552 |
| `C12_R6_narrow_noisy_drop` | 421 | `SUCCEEDED` | `SUCCEEDED` | 43.65 | 44.76 | 0.00 / 0.00 | 2.05 / 2.22 | 14.50 | 0.231 / 0.238 | 0.480 / 0.498 | 0.525 |
| `C12_R6_narrow_noisy_drop` | 422 | `SUCCEEDED` | `SUCCEEDED` | 44.04 | 44.96 | 0.00 / 0.00 | 1.80 / 2.40 | 17.30 | 0.223 / 0.227 | 0.506 / 0.481 | 0.562 |
| `C12_R6_narrow_noisy_drop` | 423 | `SUCCEEDED` | `SUCCEEDED` | 43.94 | 43.84 | 0.00 / 0.00 | 1.60 / 1.65 | 18.65 | 0.232 / 0.229 | 0.484 / 0.499 | 0.512 |
| `H01_HR1_narrow_right_pre_offset` | 421 | `SUCCEEDED` | `SUCCEEDED` | 42.05 | 41.94 | 0.00 / 0.00 | 0.20 / 0.20 | 4.85 | 0.099 / 0.096 | 0.537 / 0.535 | 0.667 |
| `H02_HR2_b3_checkin_left_swerve` | 421 | `SUCCEEDED` | `SUCCEEDED` | 63.97 | 63.87 | 0.00 / 0.00 | 0.15 / 0.10 | 14.86 | 0.087 / 0.084 | 0.503 / 0.485 | 0.596 |
| `H03_HR3_checkin_b3_right_slower` | 421 | `SUCCEEDED` | `SUCCEEDED` | 83.00 | 83.09 | 0.00 / 0.00 | 0.15 / 0.20 | 9.25 | 0.081 / 0.080 | 0.499 / 0.514 | 0.561 |
| `H04_HR4_b3_b1_stop_noisy` | 421 | `SUCCEEDED` | `SUCCEEDED` | 65.06 | 65.79 | 0.00 / 0.00 | 2.00 / 2.75 | 11.20 | 0.149 / 0.143 | 0.294 / 0.342 | 0.491 |
| `S01_R2_left_slow_022` | 421 | `SUCCEEDED` | `SUCCEEDED` | 76.79 | 76.99 | 0.00 / 0.00 | 0.15 / 0.20 | 9.45 | 0.074 / 0.074 | 0.421 / 0.444 | 0.648 |
| `S02_HR2_b3_checkin_left_slow_021` | 421 | `SUCCEEDED` | `SUCCEEDED` | 86.89 | 86.89 | 0.00 / 0.00 | 0.15 / 0.20 | 13.00 | 0.075 / 0.077 | 0.514 / 0.529 | 0.583 |
| `S03_HR1_narrow_right_slow_021` | 421 | `SUCCEEDED` | `SUCCEEDED` | 57.07 | 56.88 | 0.00 / 0.00 | 0.15 / 0.15 | 10.10 | 0.086 / 0.084 | 0.455 / 0.478 | 0.608 |
| `S04_R6_narrow_left_slow_bias` | 421 | `SUCCEEDED` | `SUCCEEDED` | 54.76 | 54.47 | 0.00 / 0.00 | 0.15 / 0.15 | 14.00 | 0.105 / 0.104 | 0.507 / 0.497 | 0.560 |

*(\*) `C07` retry hạ tầng 1 lần do Nav2 startup timeout ở attempt 1; attempt 2 chạy sạch.*

### 8.3. Phân tích nguyên nhân sai khác ở `C03_R2_left_pre_offset` (`CONFIRMED` từ trace)

Kiểm tra tương đương số học trong sai số $10^{-12}$ ở Mục 6 đã loại trừ sai khác thuật toán giữa mã sản phẩm và wrapper. Đối chiếu trace từng chu kỳ `0.05 s` của `C03` giữa `PRE` và `PROD` cho thấy nguyên nhân vật lý rõ ràng:
1. **Biên độ che khuất tường góc cua R2 vốn rất sát ngưỡng hủy `1.20 s` ở cả hai lượt:** Ngay ở lượt `PRE` thành công, `C03` đã bị che khuất tường liên tục **`1.00 s`** (`t = 46.03..46.98 s`, 20 chu kỳ), chỉ còn dư **`0.20 s`** trước ngưỡng hủy `1.20 s`.
2. **Tại khúc cua này hành khách bám gần ($d = 1.28\text{–}1.49\text{ m} < d_{\text{start}} = 1.50\text{ m}$):** Vì khách đi cùng vận tốc bình thường (`0.30 m/s`) và đứng gần, `pace_scale = 1.0` ở cả `PRE` và `PROD` trong suốt giai đoạn vào góc cua (`t = 44.0..46.0 s`).
3. **Biến thiên quỹ đạo ngẫu nhiên ~7 cm của AMCL + MPPI:** Tại `t = 45.64 s`, robot trong lượt `PROD` bám mép trong góc cua hơn `7 cm` (`y = 44.52 m` so với `44.59 m` ở `PRE`). Do đó đường nhìn bị góc tường cắt sớm hơn `0.19 s` (`t = 45.84 s` so với `46.03 s`), khiến thời lượng che khuất kéo dài **`1.25 s`** (25 chu kỳ) — vượt ngưỡng hủy `1.20 s` đúng **`0.05 s`** (1 chu kỳ) và kích hoạt `ABORTING` đúng chính sách an toàn.
4. **Giữ nguyên kết quả nghiệm thu `21/22`:** Không thay thế lượt thất bại `C03 s421` và không tăng ngưỡng mất quan sát `1.20 s`.

### 8.4. Kiểm tra độ lặp lại bổ sung trên `C03` (10 lượt Gazebo ghép cặp: 5 `exp_wrapper` vs 5 `prod_node`)

Để xác định chính xác độ nhạy và tính lặp lại của `C03`, đã chạy bổ sung 10 lượt Gazebo độc lập trên `airport_22_10_c7.sdf` (`ROS_DOMAIN_ID=42`, lưu riêng tại `c03_repeatability/`): 5 lượt `exp_wrapper` và 5 lượt `prod_node` xen kẽ trên cùng 5 seed `[501, 502, 503, 504, 505]`.

- **Nguồn được kiểm soát bởi seed:** Bộ sinh số ngẫu nhiên nhiễu/rớt khung hình của mô hình hành khách (`np.random.default_rng(seed)`). Tuy nhiên ở kịch bản `C03`, cả `noise_depth_std`, `noise_offset_std`, `frame_drop_prob` và `invalid_obs_prob` đều bằng `0.0`, nên hành khách là hoàn toàn tất định.
- **Nguồn biến thiên KHÔNG được kiểm soát bởi seed:** (1) Bộ lọc hạt AMCL (sinh hạt ngẫu nhiên nội bộ C++), (2) Bộ lấy mẫu quỹ đạo ngẫu nhiên của Nav2 MPPI Controller (C++ nội bộ), (3) Độ trễ DDS bất đồng bộ và lệch pha timer giữa các tiến trình ROS 2/Gazebo.

| Phương pháp | Seed | Kết quả | $T$ (s) | Khuất tường (s) | $t_{\text{wall,0}}$ (s) | $t_{\text{WAIT}}$ (s) | $y@x{=}79$ (m) | $d@x{=}79$ (m) | `p95\|e\|` / `max\|e\|` | Dừng (s) | Reason chính ngoài `PASS` | Va chạm / Vi phạm v |
|---|---:|---|---:|---:|---:|---:|---:|---:|---|---:|---|---:|
| `exp_wrapper` | 501 | `SUCCEEDED` | 58.98 | 0.00 | — | — | 44.692 | 1.141 | 0.558 / 0.716 | 1.45 | `EDGE_CONFLICT:26` | 0 / 0 |
| `prod_node` | 501 | `SUCCEEDED` | 89.61 | 0.00 | — | — | 44.659 | 1.108 | 0.832 / 0.832 | 31.25 | `EDGE_CONFLICT:619` | 0 / 0 |
| `exp_wrapper` | 502 | `SUCCEEDED` | 58.27 | 0.55 | 46.40 | 46.80 | 44.586 | 1.237 | 0.512 / 0.714 | 0.70 | `EDGE_CONFLICT:7`, `WAIT:4` | 0 / 0 |
| `prod_node` | 502 | `SUCCEEDED` | 89.20 | 0.00 | — | — | 44.638 | 1.114 | 0.791 / 0.798 | 31.35 | `EDGE_CONFLICT:619` | 0 / 0 |
| `exp_wrapper` | 503 | `SUCCEEDED` | 58.38 | 1.00 | 46.34 | 46.73 | 44.611 | 1.301 | 0.521 / 0.695 | 0.95 | `WAIT:13` | 0 / 0 |
| `prod_node` | 503 | `SUCCEEDED` | 59.08 | 1.15 | 45.92 | 46.37 | 44.561 | 1.280 | 0.522 / 0.697 | 1.10 | `WAIT:15` | 0 / 0 |
| `exp_wrapper` | 504 | `SUCCEEDED` | 58.16 | 0.20 | 46.71 | — | 44.595 | 1.191 | 0.544 / 0.702 | 0.45 | `EDGE_CONFLICT:4` | 0 / 0 |
| `prod_node` | 504 | `SUCCEEDED` | 58.28 | 1.00 | 45.97 | 46.37 | 44.590 | 1.302 | 0.521 / 0.714 | 1.20 | `WAIT:13`, `EDGE_CONFLICT:4` | 0 / 0 |
| `exp_wrapper` | 505 | `SUCCEEDED` | 89.50 | 0.00 | — | — | 44.640 | 1.192 | 0.777 / 0.779 | 31.30 | `EDGE_CONFLICT:619` | 0 / 0 |
| **`prod_node`** | **505** | **`SAFETY_ABORT_CANCELED`** | **46.76** | **1.20** | **45.57** | **45.97** | **44.558** | **1.278** | **0.562 / 0.635** | **1.00** | **`WAIT:16` $\to$ `ABORT` @46.76s** | **0 / 0** |

**Kết luận định lượng từ 10 lượt `C03` (`9/10 SUCCEEDED = 90.0%`, `exp_wrapper 5/5`, `prod_node 4/5`, `0` va chạm, `0` vi phạm vận tốc):**
1. **Tương quan đơn điệu trực tiếp với quỹ đạo qua góc cua `y@x=79 m`:** Biên độ biến thiên ngang tại góc cua của AMCL/MPPI là **`10.6 cm`** ở `exp_wrapper` (`44.586–44.692 m`) và **`10.1 cm`** ở `prod_node` (`44.558–44.659 m`, tổng `13.4 cm`). Khi `y@x=79 >= 44.638 m` (4/4 lượt), khuất tường bằng **`0.00 s`**; khi `y@x=79 in [44.586, 44.611 m]` (4/4 lượt), khuất tường `0.20–1.00 s` và đều `SUCCEEDED`; khi `y@x=79 <= 44.561 m`, thời gian khuất tường chạm sát ranh giới hủy `1.20 s` (`1.15 s` qua được ở `prod s503`, `1.20 s` hủy an toàn ở `prod s505`, `1.25 s` ở lượt nghiệm thu gốc `prod s421`).
2. **Cả `exp_wrapper` lẫn `prod_node` cùng xuất hiện hai chế độ vận hành giống hệt nhau:** chế độ dừng tránh xung đột sát rìa (`NAV2_EDGE_TURNING_CONFLICT_STOP: 619` chu kỳ ~`31 s`, `wall=0.00 s`, xuất hiện ở cả `exp_wrapper s505` và `prod_node s501, s502`) và chế độ ôm cua nhanh (khuất tường `0.20–1.20 s`). Điều này xác nhận độ nhạy `C03` là đặc tính hình học + ngẫu nhiên AMCL/MPPI cố hữu, không phải sai lệch khi tích hợp mã sản phẩm.

---

## 9. Kết quả kiểm thử tích hợp nhiệm vụ 9 luồng qua pipeline 5 node ROS 2 thật (`PASS`)

Thực thi tại [`test_mission_pipeline_acceptance.py`](file:///home/thuytran/ws/src/person_tracking/experiments/reactive_product_acceptance_eval/test_mission_pipeline_acceptance.py) trên `ROS_DOMAIN_ID=42` (`3 passed in 11.90s`), kết nối đồng thời 5 node sản phẩm thật: **`IntentNode` (NLU tiếng Việt + `places.json`) + `NavCommandNode` (`enable_escort=True`) + `TrackingManagerNode` + `VelocityGuardNode` (mã mới) + `VelocityWatchdogNode`**, cùng `ControllableNavServer` cho action `NavigateToPose`.

*Phân biệt nguồn dữ liệu:* Kiểm thử sử dụng bản tin `/tracking/observation` tổng hợp có cấu trúc y hệt pipeline thật; **chưa chạy với cảm biến Astra S + YOLO Pose vật lý (`NOT TESTED`)** và không phát lệnh lên robot thật.

| STT | Luồng nghiệp vụ | Kịch bản kiểm chứng trên topic ROS 2 thật | Kết quả |
|---:|---|---|---|
| 1 | Đăng ký hành khách | Giữ tay $\ge 1.5\text{ s}$ trên `/tracking/observation` $\to$ `IDLE -> LOCKED_WAIT_DESTINATION`, `locked=True` | `PASS` |
| 2 | Nhận điểm đến qua Voice NLU | `/voice/text = "Dẫn tôi đến cổng B1"` $\to$ `IntentNode` $\to$ `/voice/intent` $\to$ `NavCommandNode` $\to$ TTS ACK $\to$ gửi `NavigateToPose` | `PASS` |
| 3 | Bắt đầu dẫn đường | `NAVIGATING`, `delta_omega=0` trong vùng chết `0.40`, `pace_scale < 1` khi `d=1.80, w=0.15`, vận tốc qua `Watchdog` > 0 | `PASS` |
| 4 | Dừng khi khách tụt lại | $d = 2.60\text{ m} \to$ `DISTANCE_EXCEEDED_STOP`; $d = 2.30\text{ m} \to$ `DISTANCE_STOP_LATCHED`, đầu ra Guard & Watchdog = `(0,0,0)` | `PASS` |
| 5 | Tự tiếp tục khi khách bắt kịp | $d = 2.05\text{ m} \le 2.20\text{ m} \to$ tự nhả chốt, đầu ra `/tracking/cmd_vel_watchdog` > 0 | `PASS` |
| 6 | Tạm dừng & tiếp tục bằng giọng nói | `"Tạm dừng lại"` $\to$ `PAUSED(pause_confirmed=True)` + strict `(0,0,0)` dù Nav2 còn bơm cmd; `"Tiếp tục đi"` $\to$ `NAVIGATING` + di chuyển lại | `PASS` |
| 7 | Mất quan sát | Mất ngắn (`0.70 s`) $\to$ `WAITING_FOR_PASSENGER` + `(0,0,0)` $\to$ phục hồi `NAVIGATING`; mất dài (`> 1.20 s`) $\to$ `ABORTING` $\to$ hủy goal + `(0,0,0)` | `PASS` |
| 8 | Hủy nhiệm vụ | `"Hủy chuyến đi"` $\to$ hủy goal Nav2, `NavCommandNode` về `IDLE`, đầu ra Watchdog strict `(0,0,0)` | `PASS` |
| 9 | Hoàn thành nhiệm vụ | `NavigateToPose` trả `SUCCEEDED` $\to$ `NavCommandNode` về `IDLE`, đầu ra Watchdog strict `(0,0,0)` | `PASS` |

### 9.1. Phân tách rõ 4 cấp độ kiểm chứng trong toàn bộ quá trình nghiên cứu và nghiệm thu

| Cấp độ kiểm chứng | Thành phần thật / giả lập | Phạm vi đã thực hiện | Trạng thái |
|---|---|---|---|
| **1. Mô phỏng động học 2D** | Mô hình động học phẳng + hành khách tổng hợp (không có Gazebo/Nav2) | Sàng lọc tham số vùng chết (`reactive_fov_deadband_eval`) và 29 cấu hình corner pacing (`reactive_corner_pacing_eval`) | `PASS` (đã lưu lịch sử) |
| **2. Gazebo Harmonic + Nav2 MPPI Omni thực** | Đế mecanum Gazebo + `/scan` LiDAR + AMCL + Nav2 MPPI Omni + `Collision Monitor` + `VelocityGuardNode`/`TrackingManagerNode`/`VelocityWatchdogNode` sản phẩm thật; hành khách tổng hợp có chiếu ray-casting tường trên `airport_22_10_c7.sdf` | 22 lượt nghiệm thu sản phẩm (`21/22 SUCCEEDED`) + 10 lượt đối chứng lặp lại `C03` (`9/10 SUCCEEDED`), `0` va chạm, `0` vi phạm vận tốc | `PARTIAL` (`C03` nhạy hình học góc cua 90°) |
| **3. Pipeline ROS 2 đa-node với observation tổng hợp** | 5 node sản phẩm thật (`IntentNode` + `NavCommandNode` + `TrackingManagerNode` + `VelocityGuardNode` + `VelocityWatchdogNode`) qua topic ROS 2 thật; `/tracking/observation` tổng hợp và `ControllableNavServer` | Kiểm thử 9 luồng nghiệp vụ đầy đủ (`test_mission_pipeline_acceptance.py`) + 386 ca regression unit/integration/stress | `PASS` (`9/9` luồng, `386/386` test) |
| **4. Robot vật lý thật** | Đế mecanum ESP32-S3 + LiDAR A1 + camera Astra S + YOLO Pose CUDA + hành khách người thật trên bản đồ thật `22_10_c7` | Chưa chạy trong phiên này (chờ phê duyệt & thực hiện theo hướng dẫn Mục 12) | `NOT TESTED` |

---

## 10. Danh mục 3 biểu đồ PDF vector cho Chương 4

Tất cả được xuất dạng PDF vector (`pdf.fonttype=42`, kèm PNG xem trước đã kiểm tra trực quan không chồng lấn) trong `src/person_tracking/experiments/reactive_product_acceptance_eval/figures/`:

1. [`fig_ch4_01_continuous_deadband_trim.pdf`](file:///home/thuytran/ws/src/person_tracking/experiments/reactive_product_acceptance_eval/figures/fig_ch4_01_continuous_deadband_trim.pdf): Quy luật hiệu chỉnh ngang với vùng chết liên tục $\Delta\omega(e)$ (`b=0.40, Kp=0.50, max=0.15`), quy ước dấu camera sau, vùng sát rìa $|e|>0.70$ và đối chiếu quy luật bước cũ.
2. [`fig_ch4_02_continuous_corner_pacing.pdf`](file:///home/thuytran/ws/src/person_tracking/experiments/reactive_product_acceptance_eval/figures/fig_ch4_02_continuous_corner_pacing.pdf): Quy luật giảm tốc qua cua liên tục song tuyến $s_{\text{cp}}(d, |\omega_{\text{in}}|)$ (bản đồ đường đồng mức 2D và 2 mặt cắt 1D theo $d$ và $|\omega_{\text{in}}|$).
3. [`fig_ch4_03_velocity_guard_block_diagram.pdf`](file:///home/thuytran/ws/src/person_tracking/experiments/reactive_product_acceptance_eval/figures/fig_ch4_03_velocity_guard_block_diagram.pdf): Sơ đồ khối đầy đủ chuỗi xử lý vận tốc `VelocityGuard` $\to$ `VelocityWatchdog` $\to$ `Collision Monitor` cùng tuyến dừng tức thời fail-closed.

---

## 11. Những hạn chế còn tồn tại

1. **Che khuất góc tường cua vuông khi khách đi sát tường trong (`C03`):** Khi $d < 1.50\text{ m}$ (corner pacing không kích hoạt) và hành khách lệch sẵn sang phía góc tường trong của khúc cua 90°, thời gian khuất tường có thể dao động sát ngưỡng hủy `1.20 s` (`1.00–1.25 s`) theo sai lệch quỹ đạo vài cm của MPPI/AMCL. Đây là giới hạn hình học của cảm biến đơn camera sau, không phải lỗi tích hợp.
2. **Quán tính dừng trong plugin MecanumDrive Gazebo:** Khi `Guard` và `Collision Monitor` xuất `(0,0,0)` đột ngột ở vận tốc cao, odometry trong Gazebo vẫn mất ~0.6–0.8 s để giảm tốc về 0. Cần kiểm chứng đặc tính phanh thực tế trên đế mecanum ESP32 thật.
3. **Chưa kiểm thử trên phần cứng thật trong phiên này (`NOT TESTED`):** Độ nhiễu thực của Astra S + YOLO Pose + D2C, ánh sáng hành lang thật, trượt bánh mecanum trên sàn gạch và đáp ứng phanh cơ khí cần được xác minh ở bước thử xe thật theo Mục 12.

---

## 12. Hướng dẫn chạy và kiểm chứng trên robot thật (sau khi phê duyệt)

Thực hiện theo đúng 4 cấp độ an toàn phần cứng (bắt đầu từ Cấp B kê cao bánh, có E-stop/công tắc nguồn động cơ sẵn sàng):

### Bước 1 — Xác minh tĩnh & tham số runtime (Cấp A/B, robot đứng yên / kê cao bánh)
```bash
# Trong Dev Container /home/ws (ROS 2 Jazzy)
source /opt/ros/jazzy/setup.bash
source /home/ws/install/setup.bash

# 1) Khởi chạy Escort thật trên bản đồ 22_10_c7 (set_initial_pose=false, đợi 2D Pose Estimate)
ros2 launch person_tracking escort_navigation_real.launch.py \
  map:=/home/ws/src/linorobot2/linorobot2_navigation/maps/22_10_c7.yaml \
  use_sim_time:=false

# 2) Trong terminal khác, kiểm tra tham số runtime thực sự nạp vào escort_velocity_guard
ros2 param get /escort_velocity_guard predictive_fov_enabled       # kỳ vọng: False
ros2 param get /escort_velocity_guard deadband_offset              # kỳ vọng: 0.4
ros2 param get /escort_velocity_guard trim_kp                      # kỳ vọng: 0.5
ros2 param get /escort_velocity_guard trim_angular_max             # kỳ vọng: 0.15
ros2 param get /escort_velocity_guard corner_pacing_enabled        # kỳ vọng: True
ros2 param get /escort_velocity_guard corner_pacing_dist_start     # kỳ vọng: 1.5
ros2 param get /escort_velocity_guard corner_pacing_omega_thresh   # kỳ vọng: 0.05
ros2 param get /escort_velocity_guard corner_pacing_min_scale      # kỳ vọng: 0.3

# 3) Xác minh collision_monitor là publisher duy nhất trên /cmd_vel
ros2 topic info /cmd_vel -v
```

### Bước 2 — Khởi chạy camera Astra S + Voice và kiểm tra tại chỗ (Cấp B, bánh kê cao)
1. Khởi chạy `astra_tracking_debug.launch.py` với `launch_tracking_manager:=false` và `alignment_policy:=operator_accepted` (đã xác minh ở phiên trước).
2. Đặt vị trí robot bằng **2D Pose Estimate** trong RViz2 để `nav2_localization_gate` kích hoạt Nav2.
3. Giơ tay trước camera sau để khóa hành khách (`LOCKED_WAIT_DESTINATION`), ra lệnh `"Dẫn tôi đến cổng B1"`.
4. Theo dõi `/tracking/guard_status` (`reason_code`, `pace_scale`, `delta_omega`, `compute_ms`):
   - Đứng trong vùng $|e| \le 0.40 \Rightarrow \Delta\omega = 0$.
   - Bước lệch sang phải/trái ($|e| \approx 0.60$) $\Rightarrow$ kiểm tra đúng chiều quay CW/CCW và không giật.
   - Lùi ra xa $\ge 2.50\text{ m}$ $\Rightarrow$ bánh dừng ngay (`DISTANCE_EXCEEDED_STOP`), bước lại $\le 2.20\text{ m}$ $\Rightarrow$ tự chạy lại.
   - Che camera hoặc rời khỏi khung hình $\Rightarrow$ bánh dừng sau $\le 0.40\text{ s}$ và hủy sau $1.20\text{ s}$.
   - Thử `"Tạm dừng lại"` $\to$ kiểm tra `pause_confirmed=True` và bánh đứng im tuyệt đối $\to$ `"Tiếp tục đi"`.

### Bước 3 — Chạy thử trên sàn có giám sát (Cấp D, có người giữ E-stop)
1. Thử tuyến thẳng ngắn (`C01`), sau đó 1 khúc cua trái/phải với hành khách đi bình thường và đi chậm (`0.22 m/s`) để kiểm chứng `pace_scale` giảm tốc êm trước góc cua.
2. **Phương án rollback tức thời (không cần sửa code):**
   - Quay tạm về chế độ dự báo cũ qua đối số launch: `predictive_fov_enabled:=true`.
   - Hoặc quay về toàn bộ phiên bản trước tích hợp qua nhánh `backup/predictive-fov-20261224` / tag `backup-predictive-fov-20261224` hoặc `checkpoint-reactive-evals-20261225`.
