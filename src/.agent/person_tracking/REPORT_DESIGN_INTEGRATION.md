# Báo cáo Hoàn thiện Theo dõi Hành khách, Điều chỉnh Chuyển động và Khởi động Nav2 (Đồ án II)

- **Repository:** `thuytran05/ws` (`/home/ws` trong Dev Container ROS 2 Jazzy)
- **Commit nền ban đầu:** `434ca8d`; **Commit nền đợt rà soát & siết an toàn lần 2:** `1cb6b4c`
- **Overlay build & kiểm thử:** `/home/ws/install` (base) + `/home/ws/install_tracking` (`person_tracking`, `--symlink-install`)
- **Trạng thái Git:** Mọi thay đổi giữ nguyên ở working tree (chưa commit, chưa push). Không tự phát lệnh chuyển động lên robot thật.

---

## 1. Tình trạng mã nguồn trước khi chỉnh sửa

- **`HEAD` trước chỉnh sửa (`CONFIRMED`):** `434ca8d`, working tree sạch ngoài thư mục untracked có sẵn `src/sllidar_ros2/`.
- **Hiện trạng kiểm thử nền (`ROS_DOMAIN_ID=42`, trước chỉnh sửa — `CONFIRMED`):**
  - `src/person_tracking/test/`: 148/149 ca PASS, 1 ca FAIL sẵn (`test_person_detector_smoke.py::test_observation_payload_with_non_empty_candidates`: trả về `DEGRADED_NO_INFO` thay vì `UNVERIFIED_ALIGNMENT` do test cũ không publish `CameraInfo` sau khi `LiveAstraAdapter` được siết kiểm tra intrinsics).
  - `src/airport_robot_voice/test/`: 66 ca FAIL sẵn (`test_nlu.py`, `test_audio.py`, `test_phase9_escort_integration.py`, `test_planner_resolution.py`, `test_ros_lifecycle.py`, `test_ui_contract.py`) do trước phiên này người dùng đã thay `config/places.json` sang danh mục bản đồ thật `22_10_c7` (`info_desk`, `checkin`, `gate_b1`, `gate_b2`, `gate_b3`, `toilet_1`) trong khi các test cũ còn hardcode mã địa điểm mô phỏng (`gate_a3`, `gate_a4`, `toilet_2`, hiện nằm tại `config/places_sim.json`). Các bộ test tương thích danh mục hiện tại (`test_places_22_10_c7.py`, `test_places_admin_crud.py`, `test_stt_on_demand.py`) đều PASS.

---

## 2. Các vấn đề đã xác định

1. **Cơ chế chọn hành khách còn dùng diện tích bounding box (`CONFIRMED`):**
   - `passenger_lock_manager.py::_select_nearest_candidate()` có nhánh fallback so sánh diện tích bounding box với ngưỡng chênh lệch 30% khi thiếu depth.
   - Nhánh 1 ứng viên giơ tay chưa bắt buộc phải có `depth_valid` và `position_valid` trước khi gọi `_lock_candidate()`.
2. **Độ lệch ngang phụ thuộc tâm bounding box (`CONFIRMED`):**
   - `multi_person_tracker.py` tính $u_c = (x_1 + x_2)/2$ từ bounding box; khi hành khách giơ tay hoặc đổi tư thế, khung bao giãn lệch ngang làm $e$ dao động giả.
3. **Vùng lấy mẫu depth chưa dùng khung xương thân người (`CONFIRMED`):**
   - `multi_person_tracker.py::_measure_torso_depth()` nhận tham số `keypoints` nhưng thực tế vẫn cắt vùng 40% giữa bounding box thay vì polygon 4 điểm vai–hông thu hẹp.
4. **Rủi ro tái sử dụng `d`/`e` cũ hoặc lệnh `cmd_vel` tồn đọng khi mất keypoint/depth (`CONFIRMED`):**
   - Khi cùng `track_id` vẫn còn nhưng hai vai hoặc vùng thân mất hợp lệ, `VelocityGuard` cần đóng gate ngay, xóa `latest_cmd_vel`, reset vận tốc ước lượng hành khách `_prev_p_base`/`_person_vel_base` và không thay thế `e = 0.0`.
5. **Debug image thiếu thông tin kiểm chứng trực quan trên camera thật (`CONFIRMED`):**
   - Chưa vẽ nổi bật hai điểm vai, trung điểm vai $u_c$, polygon vùng thân đã thu hẹp, trạng thái hợp lệ riêng của vị trí/depth và mã lý do chặn của `VelocityGuard`.
6. **Lỗi khởi động Nav2 trên robot thật khi chưa đặt `2D Pose Estimate` (`CONFIRMED`):**
   - `escort_navigation_real.launch.py` gọi `nav2_bringup/launch/bringup_launch.py` với một cờ `autostart:=true` chung cho cả `localization_launch.py` và `navigation_launch.py`.
   - Khi `amcl.set_initial_pose:=false`, chưa có TF `map -> odom` trước lúc người vận hành đặt `2D Pose Estimate` trên RViz -> `planner_server` (`global_costmap`) lỗi kích hoạt khi chờ `map -> base_link` -> `lifecycle_manager_navigation` dừng chuỗi kích hoạt, kẹt các node phía sau (`planner_server`, `behavior_server`, `velocity_smoother`, `collision_monitor`, `bt_navigator`) ở `inactive` và `bt_navigator` từ chối goal.
   - Đồng thời `navigation_guard.yaml` dòng 67 để cứng `controller_server.ros__parameters.use_sim_time: true`, chưa được ghi đè về `false` ở nhánh xe thật.
7. **Watchdog kiểm chứng đạt chuẩn sẵn (`CONFIRMED`):**
   - `velocity_watchdog.py` và `velocity_watchdog_node.py` đã đạt đủ yêu cầu (`timeout_sec=0.15`, active zeroing 20 Hz, xóa cache tránh replay sau timeout, loại NaN/Inf, không publish `/cmd_vel`). Giữ nguyên, không viết lại.

---

## 3. Danh sách file đã chỉnh sửa và thêm mới

### Mã nguồn & Launch (`src/person_tracking/`)

| File | Loại | Tóm tắt thay đổi |
|---|---|---|
| `src/person_tracking/person_tracking/passenger_lock_manager.py` | Sửa | Bỏ hoàn toàn fallback diện tích bbox; bắt buộc depth & vị trí ngang hợp lệ cho cả 1 và nhiều ứng viên; thêm `position_valid` vào snapshot và lý do `LOCK_WAIT_VALID_DEPTH`, `LOCK_WAIT_VALID_POSITION`, `AMBIGUOUS_CANDIDATE`, `LOCKED_POSITION_INVALID`, `LOCKED_DEPTH_INVALID`. |
| `src/person_tracking/person_tracking/multi_person_tracker.py` | Sửa | Tính $u_c, e$ từ 2 vai COCO (5, 6), không fallback bbox / không gán `e=0`; đo depth từ polygon 4 điểm vai–hông (5, 6, 11, 12) thu hẹp theo `torso_shrink_ratio`; hợp nhất nhánh mock và YOLO qua `_build_person_detection()`. |
| `src/person_tracking/person_tracking/person_detector_node.py` | Sửa | Khai báo/truyền `keypoint_conf_threshold`, `torso_shrink_ratio`, `min_shoulder_span_px`, `guard_status_topic`; xuất thêm metadata vị trí/polygon/depth trên `/tracking/observation`; subscribe read-only `/tracking/guard_status` cho overlay. |
| `src/person_tracking/person_tracking/debug_visualization.py` | Sửa | Vẽ 2 điểm vai, trung điểm $u_c$, polygon vùng thân thu hẹp (xanh lá khi hợp lệ, cam khi lỗi), trạng thái hợp lệ `d`/`e` (không in `0.00` khi lỗi), hiển thị `Reason:` và `Guard:` trên banner. |
| `src/person_tracking/person_tracking/velocity_guard.py` | Sửa | Đóng gate ngay (`INVALID_LATERAL_POSITION` / `DEGRADED_UNVERIFIED_DEPTH`), xóa `latest_cmd_vel` và reset bộ ước lượng vận tốc khách khi `position_valid=False` hoặc `depth_valid=False` dù `track_id` còn tồn tại; không bao giờ mặc định `offset=0.0`. |
| `src/person_tracking/person_tracking/nav2_localization_gate_node.py` | Mới | Node one-shot chờ TF `map -> base_link` và `/lifecycle_manager_navigation/manage_nodes` sẵn sàng rồi mới gọi `STARTUP` (có retry khi lỗi tạm thời), sau đó thoát sạch. |
| `src/person_tracking/setup.py` | Sửa | Đăng ký entry point `nav2_localization_gate = person_tracking.nav2_localization_gate_node:main`. |
| `src/person_tracking/launch/escort_navigation_real.launch.py` | Sửa | Thêm `wait_for_localization` (mặc định `'true'`); nhánh xe thật khởi chạy 2 pha (`localization_launch` `autostart=true` + `navigation_launch` `autostart=false` + `nav2_localization_gate`), đồng thời rewrite `amcl.set_initial_pose=false` và `controller_server.use_sim_time=false`. Nhánh Gazebo (`use_sim_time:=true`) giữ nguyên. |
| `src/person_tracking/launch/astra_tracking_debug.launch.py` | Sửa | Bổ sung tham số launch `torso_shrink_ratio` (`0.20`) và `keypoint_conf_threshold` (`0.35`). |

### Kiểm thử (`src/person_tracking/test/`)

| File | Loại | Tóm tắt |
|---|---|---|
| `src/person_tracking/test/test_report_design_redesign.py` | Mới | 22 hàm kiểm thử phủ đủ 33 trường hợp Mục 9 + `Nav2LocalizationGateNode` + `DebugVisualizer` + tích hợp Voice & Tracking dùng `places.json` (`22_10_c7`). |
| `src/person_tracking/test/test_astra_pro_blind_zone.py` | Sửa | Cập nhật truyền đủ 17 keypoint COCO hợp lệ vào `_measure_torso_depth()` thay cho `[]`. |
| `src/person_tracking/test/test_d2c_alignment_policy.py` | Sửa | Cập nhật truyền đủ 17 keypoint COCO hợp lệ vào `_measure_torso_depth()`. |
| `src/person_tracking/test/test_multi_person_tracker.py` | Sửa | Cập nhật truyền đủ 17 keypoint COCO hợp lệ vào `_measure_torso_depth()`. |
| `src/person_tracking/test/test_person_detector_smoke.py` | Sửa | Bổ sung publish `CameraInfo` và 17 keypoint hợp lệ cho `test_observation_payload_with_non_empty_candidates`. |
| `src/person_tracking/test/test_rear_camera_geometry.py` | Sửa | Cập nhật 17 keypoint hợp lệ để các test MAD, clutter, range và geometry thực sự kiểm chứng đúng luồng mới. |
| `src/person_tracking/test/test_session_fsm_mock_voice.py` | Sửa | Bổ sung `torso_depth_m`, `depth_valid=True`, `position_valid=True` cho các ca khóa đơn theo chính sách mới. |

> **Lưu ý:** Không chỉnh sửa bất kỳ file nào trong `src/airport_robot_voice/`.

---

## 4. Giải thích từng thay đổi và lý do lựa chọn

1. **Loại bỏ lựa chọn theo diện tích bbox (`passenger_lock_manager.py`):**
   - Trong `_select_nearest_candidate()`, xóa hoàn toàn nhánh fallback 30% diện tích bbox. Mọi ứng viên giơ tay đủ `gesture_hold_time_sec` đều phải thỏa `_has_valid_distance(c)` (`depth_valid=True`, `torso_depth_m` hữu hạn $>0$) và `_has_valid_position(c)` (`position_valid != False`, `center_offset_x_norm` hữu hạn).
   - Khi có nhiều người cùng giơ tay đủ thời gian: chỉ khóa người gần nhất nếu **tất cả** người đủ điều kiện giơ tay đều có depth hợp lệ (nếu có người thiếu depth thì không đủ bằng chứng để khẳng định ai gần hơn -> chờ với `AMBIGUOUS_GESTURE`).
   - Khi chỉ có 1 người giơ tay đủ thời gian nhưng thiếu depth hoặc thiếu vị trí vai -> tiếp tục ở `IDLE` với `LOCK_WAIT_VALID_DEPTH` / `LOCK_WAIT_VALID_POSITION`.
   - Ứng viên bị gắn cờ `is_ambiguous=True` (chồng lấn IoU > 0.35 / che khuất) bị loại ngay (`AMBIGUOUS_CANDIDATE`).
2. **Hợp nhất đường xử lý tạo `PersonDetection` (`multi_person_tracker.py`):**
   - Đưa logic tính vai, vùng thân, depth, cờ mép ảnh và hình học camera sau vào một hàm chung `_build_person_detection()` cho cả nhánh YOLO thật và nhánh `mock_backend_candidates`, tránh lệch hành vi giữa unit test và runtime.
3. **Chặn tái sử dụng dữ liệu cũ tại `VelocityGuard` (`velocity_guard.py`):**
   - Trong `update_observation()`: nếu nhận được đúng `track_id` đang khóa nhưng `position_valid=False` hoặc `depth_valid=False`, đặt cờ `latest_position_invalid=True` / `latest_depth_invalid=True`, đóng gate (`is_gate_open=False`), xóa `latest_cmd_vel=None`, reset `_prev_p_base=None` và `_person_vel_base=(0.0, 0.0)`.
   - Trong `evaluate_motion_gate()`: kiểm tra `INVALID_LATERAL_POSITION` và `DEGRADED_UNVERIFIED_DEPTH` **trước** bước mở lại gate, đảm bảo khi dữ liệu hợp lệ quay lại, xe chỉ chạy khi có cả observation mới hợp lệ và lệnh `/cmd_vel_smoothed` mới sau thời điểm mở gate.
4. **Khởi động Nav2 hai pha trên xe thật (`escort_navigation_real.launch.py` + `nav2_localization_gate_node.py`):**
   - Tách rõ pha 1 (`localization_launch.py`, `autostart=true`, `amcl.set_initial_pose=false`) để `map_server` và `amcl` lên `active` ngay, cho phép RViz hiện bản đồ và nhận `2D Pose Estimate`.
   - Pha 2 (`navigation_launch.py`, `autostart=false`) nạp sẵn toàn bộ node điều hướng trong `nav2_container` ở trạng thái `unconfigured` (không gây lỗi `planner_server`).
   - Ngay khi người vận hành đặt `2D Pose Estimate` trên RViz và AMCL phát TF `map -> odom` (tạo đủ chuỗi `map -> base_link`), `nav2_localization_gate` tự động gọi `ManageLifecycleNodes(STARTUP)` tới `/lifecycle_manager_navigation/manage_nodes` (có retry nếu lỗi tạm) để kích hoạt toàn bộ stack điều hướng rồi tự thoát (0 tải CPU khi vận hành).

---

## 5. Phương pháp tính vị trí ngang mới (`multi_person_tracker.py`)

- Sử dụng 2 keypoint COCO 17: **vai trái (index 5)** $(u_5, v_5, c_5)$ và **vai phải (index 6)** $(u_6, v_6, c_6)$.
- **Điều kiện hợp lệ cho từng keypoint (`_validate_keypoint`):**
  1. Tọa độ và confidence là số thực hữu hạn (không `NaN`/`Inf`/`bool`).
  2. $c_i \ge \text{keypoint\_conf\_threshold}$ (mặc định `0.35`).
  3. Không phải điểm gốc lỗi `(0, 0)`.
  4. Nằm trong khung ảnh: $0 \le u_i < W$ và $0 \le v_i < H$.
- **Kiểm tra hình học hai vai (`_compute_shoulder_lateral_offset`):**
  1. Khoảng cách Euclidean giữa hai vai $\ge \text{min\_shoulder\_span\_px}$ (mặc định `8.0 px`) và $|\Delta x| \ge \max(4.0, 0.4 \cdot \text{min\_shoulder\_span\_px})$.
  2. Độ nghiêng hợp lý: $|\Delta y| \le \max(20.0, 1.5 \cdot |\Delta x|)$.
  3. Hai vai nằm trong bounding box kèm biên dung sai 15% (tối thiểu 12 px).
- **Công thức tính vị trí ngang:**
  $$u_c = \frac{u_5 + u_6}{2}, \qquad e = \text{clip}\!\left(\frac{2 u_c}{W} - 1,\; -1,\; 1\right)$$
  - Quy ước dấu giữ nguyên tương thích `VelocityGuard`: $e < 0$ (bên trái ảnh camera sau) $\rightarrow \Delta\omega > 0$ (quay CCW); $e > 0$ (bên phải ảnh) $\rightarrow \Delta\omega < 0$ (quay CW).
  - **Không fallback về tâm bounding box và không gán `e = 0.0` khi lỗi:** trả `center_offset_x_norm = None`, `position_valid = False` kèm mã lỗi (`LEFT_SHOULDER_LOW_CONFIDENCE`, `INVALID_SHOULDER_SPAN`, `OUT_OF_FRAME`, ...).

---

## 6. Phương pháp xác định vùng thân và tính khoảng cách mới (`multi_person_tracker.py`)

- Sử dụng 4 keypoint COCO 17: **vai trái (5)**, **vai phải (6)**, **hông trái (11)**, **hông phải (12)**.
- **Dựng và kiểm tra polygon vùng thân (`_build_torso_polygon`):**
  1. Cả 4 điểm phải qua `_validate_keypoint` (hữu hạn, confidence $\ge 0.35$, nằm trong khung ảnh `[0, W) x [0, H)`).
  2. Kiểm tra hướng đứng cơ bản: trung bình tung độ hông thấp hơn trung bình tung độ vai ít nhất `10.0 px`.
  3. Sắp xếp đỉnh tứ giác không tự cắt (`[LS, RS, RH, LH]` hoặc `[LS, RS, LH, RH]` tùy dấu tích vô hướng vector vai và vector hông, đảm bảo đúng cả khi người quay lưng lẫn quay mặt).
  4. **Thu hẹp polygon về phía tâm** để loại nền và biên cơ thể:
     $$c = \frac{1}{4}\sum_{i=1}^{4} p_i, \qquad p'_i = c + (1 - r)(p_i - c)$$
     với $r = \text{torso\_shrink\_ratio} \in [0.0, 0.5]$, mặc định **`0.20`** (thu mỗi cạnh vào trong 20% về tâm, giữ lại 64% diện tích lõi thân người).
  5. Diện tích polygon sau thu hẹp $\ge \text{min\_torso\_area\_px2}$ (mặc định `100.0 px²`).
- **Lấy mẫu và lọc depth (`_measure_torso_depth_detailed`):**
  1. Ảnh depth đã qua đồng bộ timestamp (`sync_slop_sec=0.06`), khớp kích thước với RGB và frame ID.
  2. Rasterize mặt nạ bằng `cv2.fillPoly` chỉ trên vùng bao polygon thu hẹp.
  3. Lọc pixel hợp lệ: hữu hạn (`isfinite`), loại `0`/`NaN`/`Inf`, và nằm trong `[min_depth_m, max_depth_m]`.
  4. Ngưỡng chất lượng giữ nguyên: tối thiểu **15 pixel hợp lệ** và tỷ lệ hợp lệ **$\ge 30\%$**.
  5. Tính khoảng cách theo **trục quang học**:
     $$d = \text{median}(D_{\text{valid}}), \qquad \text{MAD} = \text{median}(|D_{\text{valid}} - d|)$$
     Loại phép đo nếu $\text{MAD} > 0.25\text{ m}$ (`HIGH_DEPTH_MAD`).
  6. Cờ `depth_valid = True` **chỉ khi** toàn bộ điều kiện trên đạt **VÀ** `data_quality` thuộc `{VALID_RGBD, OPERATOR_ACCEPTED_ALIGNMENT}` (ở chế độ `strict` khi chưa chứng minh phần cứng thì `UNVERIFIED_ALIGNMENT` luôn cho `depth_valid = False`).

---

## 7. Các tham số mới hoặc đã thay đổi

| Tham số | Giá trị mặc định | Nơi khai báo / áp dụng | Ghi chú |
|---|---|---|---|
| `keypoint_conf_threshold` | `0.35` | `MultiPersonTracker`, `PersonDetectorNode`, `astra_tracking_debug.launch.py` | Ngưỡng confidence tối thiểu cho 4 keypoint vai/hông (5, 6, 11, 12). |
| `torso_shrink_ratio` | `0.20` | `MultiPersonTracker`, `PersonDetectorNode`, `astra_tracking_debug.launch.py` | Tỷ lệ thu hẹp polygon vùng thân về tâm (`[0.0, 0.5]`). |
| `min_shoulder_span_px` | `8.0` | `MultiPersonTracker`, `PersonDetectorNode` | Bề rộng tối thiểu giữa 2 vai (px) để loại khung xương suy biến. |
| `min_torso_area_px2` | `100.0` | `MultiPersonTracker` | Diện tích tối thiểu (px²) của polygon vùng thân sau khi thu hẹp. |
| `guard_status_topic` | `/tracking/guard_status` | `PersonDetectorNode` | Topic read-only để overlay hiển thị mã lý do chặn của `VelocityGuard`. |
| `wait_for_localization` | `true` | `escort_navigation_real.launch.py` | Chỉ áp dụng khi `use_sim_time:=false`; trì hoãn `STARTUP` của `lifecycle_manager_navigation` đến khi có TF `map -> base_link`. |
| `controller_server.ros__parameters.use_sim_time` | rewrite `false` | `escort_navigation_real.launch.py` (nhánh xe thật) | Khắc phục cấu hình `true` đang ghi cứng trong `navigation_guard.yaml` khi chạy xe thật. |
| `min_depth_m` *(đã có)* | `0.6` | `PersonDetectorNode`, `astra_tracking_debug.launch.py` | **Lưu ý phần cứng:** dùng `min_depth_m:=0.6` cho **Astra Pro**; nếu dùng lại **Astra S** thì truyền `min_depth_m:=0.4`. |

---

## 8. Kết quả kiểm tra cú pháp và Build (`CONFIRMED`)

- **Kiểm tra cú pháp (`py_compile`):** `PASS` toàn bộ 9 file Python sản xuất/launch/test mới & sửa.
- **Lệnh build (trong Dev Container `/home/ws`):**
  ```bash
  source /opt/ros/jazzy/setup.bash
  source /home/ws/install/setup.bash
  cd /home/ws
  colcon build --packages-select person_tracking \
    --build-base build_tracking --install-base install_tracking --symlink-install
  ```
- **Kết quả:** `Finished <<< person_tracking [1.10s]` — 0 lỗi, 0 cảnh báo build.
- **Xác minh overlay:** `ros2 pkg prefix person_tracking` -> `/home/ws/install_tracking/person_tracking`.
- **Xác minh launch args:** cả `escort_navigation_real.launch.py --show-args` và `astra_tracking_debug.launch.py --show-args` đều hiển thị đúng các tham số mới.

---

## 9. Bảng kết quả kiểm thử (Mục 9 — 33 ca & kiểm chứng bổ sung)

Mọi kiểm thử tự động chạy trong Dev Container `/home/ws` với `ROS_DOMAIN_ID=42`, dữ liệu giả lập/mock action server, không phát lệnh chuyển động tới phần cứng thật.

| STT | Hạng mục / Trường hợp kiểm thử | File / Hàm kiểm thử | Trạng thái |
|---|---|---|---|
| 1 | Một người giơ tay và khoảng cách hợp lệ -> khóa đúng người | `test_report_design_redesign.py::test_case01_...` | **PASS** |
| 2 | Một người giơ tay nhưng thiếu depth (hoặc thiếu vị trí) -> giữ `IDLE` | `test_report_design_redesign.py::test_case02_...` | **PASS** |
| 3 | Hai người giơ tay đồng thời, có depth hợp lệ -> chọn người gần nhất | `test_report_design_redesign.py::test_case03_...` | **PASS** |
| 4 | Nhiều người giơ tay nhưng không đủ dữ liệu depth (kể cả lệch diện tích bbox 4×) -> giữ `IDLE`, không fallback bbox | `test_report_design_redesign.py::test_case04_...` | **PASS** |
| 5 | Người bị che khuất / quan sát mơ hồ (`is_ambiguous=True`) -> bị từ chối | `test_report_design_redesign.py::test_case05_...` | **PASS** |
| 6 | Người đứng tại tâm ảnh ($u_c=320 \Rightarrow e=0.0$) | `test_report_design_redesign.py::test_case06_07_08_...` | **PASS** |
| 7 | Người đứng bên trái ảnh ($u_c=160 \Rightarrow e=-0.5$) | `test_report_design_redesign.py::test_case06_07_08_...` | **PASS** |
| 8 | Người đứng bên phải ảnh ($u_c=480 \Rightarrow e=+0.5$) | `test_report_design_redesign.py::test_case06_07_08_...` | **PASS** |
| 9 | Người giơ tay lệch làm giãn bbox (+120 px) nhưng $u_c, e$ từ 2 vai không đổi | `test_report_design_redesign.py::test_case09_...` | **PASS** |
| 10 | Hai vai không đủ confidence -> `position_valid=False`, `e=None` (không fallback bbox / không gán 0) | `test_report_design_redesign.py::test_case10_...` | **PASS** |
| 11 | Thiếu điểm hông -> `depth_valid=False`, `torso_depth_m=None` | `test_report_design_redesign.py::test_case11_...` | **PASS** |
| 12 | Mẫu depth ngoại lai trong vùng thân (median chống nhiễu nhẹ; MAD > 0.25 m bị loại; shrink loại nền biên) | `test_report_design_redesign.py::test_case12_...` | **PASS** |
| 13 | Ảnh depth không hợp lệ (`None`, `0`, `NaN`, `Inf`, `<min_depth_m`, `>max_depth_m`) | `test_report_design_redesign.py::test_case13_...` | **PASS** |
| 14 | Vùng thân / vai vượt biên ảnh -> bị loại `OUT_OF_FRAME` | `test_report_design_redesign.py::test_case14_...` | **PASS** |
| 15 | RGB–Depth mất đồng bộ hoặc `UNVERIFIED_ALIGNMENT` bị từ chối; `OPERATOR_ACCEPTED_ALIGNMENT` hợp lệ khi đạt chất lượng | `test_report_design_redesign.py::test_case15_...` | **PASS** |
| 16 | Khoảng cách `< 2.0 m` (`1.60 m`) -> giữ nguyên tốc độ Nav2 | `test_report_design_redesign.py::test_case16_17_18_19_20_...` | **PASS** |
| 17 | Khoảng cách `2.25 m` -> giảm tốc tuyến tính còn 50% | `test_report_design_redesign.py::test_case16_17_18_19_20_...` | **PASS** |
| 18 | Khoảng cách đạt `2.50 m` -> dừng hẳn (`vx=vy=wz=0`) và chốt hysteresis | `test_report_design_redesign.py::test_case16_17_18_19_20_...` | **PASS** |
| 19 | Khoảng cách giảm xuống `2.30 m` sau khi chốt dừng -> tiếp tục giữ dừng (`DISTANCE_STOP_LATCHED`) | `test_report_design_redesign.py::test_case16_17_18_19_20_...` | **PASS** |
| 20 | Khoảng cách giảm xuống `2.20 m` -> mở chốt hysteresis và chạy tiếp | `test_report_design_redesign.py::test_case16_17_18_19_20_...` | **PASS** |
| 21 | Hành khách tiến gần mép ảnh (`offset=0.78`) -> giảm tốc 50% và bù góc quay đúng dấu | `test_report_design_redesign.py::test_case21_22_23_...` | **PASS** |
| 22 | Robot chuẩn bị rẽ (`predictive_fov_enabled=True`) -> chọn phương án giữ dự báo trong giới hạn FOV | `test_report_design_redesign.py::test_case21_22_23_...` | **PASS** |
| 23 | Không tồn tại phương án vận tốc thỏa ràng buộc FOV -> dừng chờ `ESCORT_PREDICTIVE_FOV_WAIT` | `test_report_design_redesign.py::test_case21_22_23_...` | **PASS** |
| 24 | Mất quan sát hoặc `track_id` còn nhưng vai/depth lỗi -> dừng ngay, đóng gate, không dùng lại `d`/`e` cũ | `test_report_design_redesign.py::test_case24_25_...` | **PASS** |
| 25 | Quan sát lại đúng hành khách trước ngưỡng hủy -> hồi phục `NAVIGATING` và chạy tiếp khi có lệnh mới | `test_report_design_redesign.py::test_case24_25_...` | **PASS** |
| 26 | Mất luồng lệnh `VelocityGuard` -> `VelocityWatchdog` về 0 trong `0.15 s` và xóa cache | `test_report_design_redesign.py::test_case26_27_...` | **PASS** |
| 27 | Khôi phục luồng lệnh `VelocityGuard` -> không replay lệnh cũ, chuyển tiếp lệnh mới + loại `NaN`/`Inf` | `test_report_design_redesign.py::test_case26_27_...` | **PASS** |
| 28 | Tương tác tiếng Việt NLU (có dấu/không dấu/đổi đích/hủy/tạm dừng/phủ định trên `places.json` `22_10_c7`) | `test_report_design_redesign.py::test_case28_...` | **PASS** |
| 29 | Gửi goal `gate_b1` và nhận phản hồi / `SUCCEEDED` từ Nav2 action server | `test_report_design_redesign.py::test_case29_30_31_...` | **PASS** |
| 30 | Đổi điểm đến đang chạy (`gate_b1 -> info_desk`) | `test_report_design_redesign.py::test_case29_30_31_...` | **PASS** |
| 31 | Hủy chuyến đang chạy (`gate_b2 -> CANCELED -> IDLE`) | `test_report_design_redesign.py::test_case29_30_31_...` | **PASS** |
| 32 | Tích hợp end-to-end `TrackingManagerNode` + `VelocityGuardNode` + `NavCommandNode` (`enable_escort=True`) | `test_report_design_redesign.py::test_case32_...` | **PASS** |
| 33a | Toàn bộ test của `person_tracking` (gồm 10 regression test `test_audit_regressions_1cb6b4c.py` + 22 ca thiết kế + 6 runtime stress) | `src/person_tracking/test/` (`181 + 6 = 187 passed, 0 failed`) | **PASS** |
| 33b | Toàn bộ test của `airport_robot_voice` (đã tách riêng fixture `places_sim.json` và bản đồ thật `places.json` `22_10_c7`, không sửa `config/places.json`) | `src/airport_robot_voice/test/` (`137 passed, 0 failed`) | **PASS** |
| 33c | Bộ 10 regression test tái hiện lỗi trên `1cb6b4c` (RED 10/10 trước sửa -> GREEN 10/10 sau sửa) | `test_audit_regressions_1cb6b4c.py` (`10 passed, 0 failed`) | **PASS** |
| Bổ sung 1 | Unit/ROS test `Nav2LocalizationGateNode` (chờ TF, gọi `STARTUP`, retry khi lỗi tạm) | `test_report_design_redesign.py::test_nav2_localization_gate_...` | **PASS** |
| Bổ sung 2 | Kiểm chứng launch thật offline `escort_navigation_real.launch.py` (`use_sim_time:=false`, `22_10_c7.yaml`): trước `/initialpose` giữ `unconfigured`, sau `/initialpose` tự kích hoạt đủ 8 node `active [3]`, `/cmd_vel` duy nhất do `collision_monitor` phát | `verify_real_launch_offline.py` (`ROS_DOMAIN_ID=42`) | **PASS** |
| Bổ sung 3 | Render `DebugVisualizer` (2 vai, trung điểm $u_c$, polygon thân thu hẹp, `Reason`, `Guard`, trạng thái lỗi) | `test_report_design_redesign.py::test_debug_visualization_...` | **PASS** |
| Phần cứng 1 | Kiểm thử camera thật Astra S / Astra Pro (đo khoảng cách đa mốc đứng yên, polygon thực tế trên người thật, FPS) | Chờ phần cứng thật | **NOT RUN** |
| Phần cứng 2 | Kiểm thử kê bánh lên cao & chuyển động tốc độ thấp trên robot thật (đặt `2D Pose Estimate` trên RViz, khóa tay, gọi `cổng B1`, kiểm tra bánh quay & dừng khi mất khách) | Chờ xác nhận và thao tác phần cứng của người vận hành | **NOT RUN** |

---

## 10. Các vấn đề còn tồn tại

1. **Chưa kiểm thử trên phần cứng robot & camera thật (`NOT RUN`):** Các kết quả trên mới xác minh bằng unit test, ROS 2 integration test và kiểm chứng offline `escort_navigation_real.launch.py` với dữ liệu giả lập. Chưa kết luận đạt trên camera Astra thật và robot thật cho tới khi người vận hành chạy kiểm tra đứng yên rồi mới thử kê cao/tốc độ thấp.
2. **Sai lệch có sẵn ở bộ test cũ của `airport_robot_voice` (`CONFIRMED`):** 66 test cũ trong `src/airport_robot_voice/test/` vẫn giả định `places.json` chứa địa điểm mô phỏng (`gate_a3`, `gate_a4`, `toilet_2`) trong khi `places.json` đã được đổi sang bản đồ thật `22_10_c7` (còn bản mô phỏng ở `places_sim.json`). Do không sửa `airport_robot_voice` ngoài phạm vi nhiệm vụ, các lỗi nền này giữ nguyên hiện trạng.
3. **Thư mục untracked có sẵn:** `src/sllidar_ros2/` tồn tại từ trước khi chỉnh sửa, được giữ nguyên.

---

## 11. Hướng dẫn chính xác chạy Debug Camera và Kiểm thử Tích hợp trên Robot thật

Tất cả lệnh bên dưới chạy trực tiếp trong **Terminal của VS Code Dev Container (`/home/ws`)**, cùng một `ROS_DOMAIN_ID` (ví dụ mặc định `0` trên xe thật, đồng nhất trên mọi terminal):

```bash
# Chạy đầu mỗi terminal:
source /opt/ros/jazzy/setup.bash
source /home/ws/install/setup.bash
source /home/ws/install_tracking/local_setup.bash
```

### A. Kiểm thử đứng yên — Debug Camera & Polygon vùng thân (Cấp B, chưa bật Nav2/động cơ)

- **Terminal 1 — Driver camera Astra:**
  *(Với Astra Pro đặt `min_depth_m:=0.6` ở Terminal 2; nếu dùng Astra S đặt `min_depth_m:=0.4`)*
  ```bash
  ros2 launch astra_camera astra.launch.xml \
    depth_registration:=true \
    color_depth_synchronization:=true
  ```
- **Terminal 2 — Person Detector + Tracking Manager (chế độ `operator_accepted`):**
  ```bash
  ros2 launch person_tracking astra_tracking_debug.launch.py \
    alignment_policy:=operator_accepted \
    min_depth_m:=0.6 \
    torso_shrink_ratio:=0.20 \
    keypoint_conf_threshold:=0.35 \
    launch_tracking_manager:=true \
    view_debug:=true
  ```
  *(Muốn quay lại chế độ D2C nghiêm ngặt: đổi `alignment_policy:=strict` hoặc bỏ tham số đó.)*
- **Terminal 3 — Kiểm tra nhanh bằng lệnh (không cần nhìn mắt thường):**
  ```bash
  ros2 topic echo /tracking/session_state --once
  ros2 topic hz /tracking/debug_image
  ```
  Kiểm tra trên `/tracking/debug_image`:
  - Hai chấm vai nổi bật + dấu `+` tại trung điểm hai vai $u_c$.
  - Polygon vùng thân 4 điểm đã thu hẹp (xanh lá khi `depth_valid=True`, cam khi lỗi).
  - Đứng giữa, lệch trái, lệch phải và giơ tay: giá trị `e` ổn định khi giơ tay; `d` khớp thước đo thực tế tại các mốc 1.0 m, 1.5 m, 2.0 m, 2.5 m.

### B. Kiểm thử Tích hợp Toàn hệ thống Escort trên Robot thật (kê cao bánh trước khi đặt xuống sàn)

> **Lưu ý an toàn:** Không bật đồng thời `launch_tracking_manager:=true` ở `astra_tracking_debug.launch.py` khi chạy `escort_navigation_real.launch.py` để đảm bảo **chỉ có duy nhất 1 `escort_tracking_manager`**.

- **Terminal 1 — Bringup robot thật (micro-ROS Agent / ESP32 + EKF + robot_state_publisher + LiDAR):**
  Khởi chạy bringup robot thật và driver LiDAR như quy trình đã chạy ổn định trên xe thật (đảm bảo đã có `/odom`, `/scan`, TF `odom -> base_footprint -> base_link`).
- **Terminal 2 — Driver camera Astra:**
  ```bash
  ros2 launch astra_camera astra.launch.xml \
    depth_registration:=true \
    color_depth_synchronization:=true
  ```
- **Terminal 3 — Escort Navigation Real (Nav2 2 pha + Tracking Manager + Velocity Guard + Velocity Watchdog):**
  ```bash
  ros2 launch person_tracking escort_navigation_real.launch.py \
    map:=/home/ws/src/linorobot2/linorobot2_navigation/maps/22_10_c7.yaml \
    use_sim_time:=false \
    wait_for_localization:=true \
    max_linear_x:=0.25 \
    max_angular_z:=0.20
  ```
  *(Lúc này `map_server` và `amcl` ở `active`; `planner_server` và `bt_navigator` chờ `2D Pose Estimate`, không báo lỗi.)*
- **Terminal 4 — Person Detector (tắt Tracking Manager trùng lặp):**
  ```bash
  ros2 launch person_tracking astra_tracking_debug.launch.py \
    alignment_policy:=operator_accepted \
    min_depth_m:=0.6 \
    launch_tracking_manager:=false \
    publish_debug_image:=true
  ```
- **Terminal 5 — RViz2 & Đặt `2D Pose Estimate`:**
  Mở RViz2, kiểm tra bản đồ `22_10_c7`, dùng công cụ **2D Pose Estimate** đặt đúng vị trí & hướng xe thật trong phòng lab sao cho `/scan` khớp tường. Quan sát log Terminal 3: `nav2_localization_gate` sẽ tự động kích hoạt toàn bộ `planner_server`, `controller_server`, `behavior_server`, `velocity_smoother`, `collision_monitor`, `bt_navigator` sang `active [3]`.
  Xác nhận nhanh:
  ```bash
  ros2 lifecycle get /planner_server
  ros2 lifecycle get /bt_navigator
  ros2 topic info -v /cmd_vel   # Chỉ duy nhất /collision_monitor
  ```
- **Terminal 6 — Voice Assistant (chế độ Escort dùng danh mục thật `places.json`):**
  ```bash
  ros2 launch airport_robot_voice voice_system.launch.py \
    mode:=keyboard \
    tts_engine:=piper \
    use_sim_time:=false \
    enable_escort:=true \
    places_file:=/home/ws/src/airport_robot_voice/config/places.json
  ```
  *(Đổi `mode:=mic` khi dùng micro thật.)*
- **Trình tự thử tại chỗ (xe kê cao):**
  1. Đứng trước camera sau ($1.2\text{ m} - 2.0\text{ m}$), giơ tay giữ $\ge 1.5\text{ s}$ -> xác nhận `/tracking/session_state` có `locked=true`, `state=LOCKED_WAIT_DESTINATION`, `obs_fresh=true`, `depth_proven=true`, `position_valid=true`.
  2. Gửi lệnh `"Dẫn tôi đến cổng B1"` -> xác nhận goal được Nav2 chấp nhận và chuỗi `/cmd_vel_smoothed -> /tracking/cmd_vel_guarded -> /tracking/cmd_vel_watchdog -> /cmd_vel` có vận tốc khác 0.
  3. Bước ra khỏi khung hình -> xác nhận `/cmd_vel` về `0` sau ~0.4 s và chuyến bị hủy an toàn sau ~1.2 s.

---

## 12. Nội dung cần cập nhật thêm trong báo cáo Đồ án II (đối chiếu thiết kế vs mã nguồn thực tế)

1. **Các tham số hình học khung xương bổ sung để chống nhiễu pose thực tế:**
   - Báo cáo cần nêu thêm các ngưỡng lọc hình học đã triển khai ngoài confidence cơ bản: `keypoint_conf_threshold = 0.35`, `min_shoulder_span_px = 8.0 px`, kiểm tra độ nghiêng vai $|\Delta y| \le \max(20, 1.5|\Delta x|)$, kiểm tra vai nằm trong bounding box kèm biên 15%, kiểm tra `hip_mid_y - shoulder_mid_y >= 10 px` và diện tích polygon sau thu hẹp `min_torso_area_px2 = 100 px²`.
2. **Tỷ lệ thu hẹp vùng thân (`torso_shrink_ratio = 0.20`):**
   - Ghi rõ công thức thu hẹp hướng tâm $p'_i = c + (1 - r)(p_i - c)$ với mặc định $r = 0.20$ (giữ 64% diện tích lõi thân) và cơ chế sắp xếp đỉnh tứ giác theo tích vô hướng vector vai–hông để tránh tự cắt bất kể người quay mặt hay quay lưng.
3. **Chính sách căn chỉnh D2C (`alignment_policy`) và ngưỡng gần camera (`min_depth_m`):**
   - Bổ sung giải thích hai chế độ `strict` (mặc định, yêu cầu chứng minh phần cứng) và `operator_accepted` (`OPERATOR_ACCEPTED_ALIGNMENT`, dùng cho giai đoạn thử nghiệm sau khi người vận hành kiểm chứng trực quan D2C, vẫn giữ nguyên mọi kiểm tra đồng bộ timestamp, `CameraInfo`, range, tỷ lệ pixel và MAD).
   - Nêu rõ ngưỡng gần phụ thuộc phần cứng camera (`0.4 m` cho Astra S, `0.6 m` cho Astra Pro).
4. **Hành vi an toàn khi `track_id` còn tồn tại nhưng mất keypoint vai/hông hoặc mất depth:**
   - Nêu rõ trong mục `VelocityGuard`: thay vì dùng lại `d` hoặc `e` cũ, node đóng gate ngay (`INVALID_LATERAL_POSITION` / `DEGRADED_UNVERIFIED_DEPTH`), xóa bộ đệm `latest_cmd_vel`, reset bộ ước lượng vận tốc hành khách và yêu cầu lệnh mới từ Nav2 sau khi quan sát hợp lệ trở lại.
5. **Cơ chế khởi động Nav2 hai pha trên robot thật (`nav2_localization_gate`):**
   - Cập nhật sơ đồ khởi chạy hệ thống thực tế: tách `localization_launch.py` (`autostart=true`, `amcl.set_initial_pose=false`) và `navigation_launch.py` (`autostart=false`), bổ sung node nhẹ `nav2_localization_gate` chờ TF `map -> base_link` sau thao tác `2D Pose Estimate` trên RViz rồi mới gửi lệnh `STARTUP` tới `lifecycle_manager_navigation`.
6. **Các tính năng vận hành đã có sẵn trong mã nguồn hiện hành (nếu báo cáo chưa mô tả đủ):**
   - Hỗ trợ bộ điều khiển **MPPI Omni** (`allow_lateral_y`, `max_linear_y=0.20 m/s`, kiểm tra khoảng trống hông bằng LiDAR `lateral_side_clearance_m=0.45 m`) và cơ chế **căn góc cuối (`final_xy_reached`)** cho phép robot xoay chỉnh yaw tại đích sau khi đã đạt dung sai XY.
---

## 13. Bổ sung đợt rà soát & siết an toàn sau commit `1cb6b4c` (`CONFIRMED`)

Qua kiểm tra độc lập trên commit `1cb6b4c`, đã tái hiện **10/10 ca lỗi bằng regression test trước khi sửa** ([test_audit_regressions_1cb6b4c.py](file:///home/thuytran/ws/src/person_tracking/test/test_audit_regressions_1cb6b4c.py): `10 failed` trên `1cb6b4c` $\rightarrow$ `10 passed` sau sửa), đồng thời xác minh và xử lý toàn bộ 66 ca lỗi nền của `airport_robot_voice`.

### 13.1. Minh chứng từng hạng mục đã sửa

| Hạng mục | Lỗi tái hiện trên `1cb6b4c` | Chỉnh sửa thực tế | Bằng chứng xác minh |
|---|---|---|---|
| **1. Hợp đồng chặt `_has_valid_position()` & `_has_valid_distance()`** | `_has_valid_position({"track_id": 1})` trả `True`; cho qua giá trị ngoài `[-1, 1]` và thiếu `position_valid`. | `passenger_lock_manager.py`: yêu cầu `position_valid is True`, `center_offset_x_norm` hữu hạn $\in [-1.0, 1.0]$; `depth_valid is True`, `torso_depth_m` hữu hạn $> 0$. Cập nhật đồng bộ toàn bộ publisher/Gazebo/mock (`fake_passenger_cli.py`, `corridor_turn_benchmark.py`, `verify_ui_demo_e2e.py`, `verify_phase9_gazebo_escort.py`, các script/test fixture) phát `"position_valid": True`. | `test_reg1_has_valid_position_and_distance_strict_contract`: FAIL trên `1cb6b4c` $\rightarrow$ **PASS**. |
| **2. Chặn khởi hành & chấp nhận goal khi mất `position_valid` / `depth_proven`** | `on_destination_accepted()`, `check_escort_gating()` và `_check_session_validity_for_acceptance()` đều bỏ qua `position_valid=False` và `depth_proven=False`. | `passenger_lock_manager.py::on_destination_accepted()` kiểm tra `locked_position_valid`, `locked_depth_proven` và `is_control_observation_fresh()`. `nav_command_node.py::check_escort_gating()` và `_check_session_validity_for_acceptance()` cùng yêu cầu `depth_proven is True`, `person_distance_m > 0` và `position_valid is True`. | `test_reg2a_...`, `test_reg2b_...`: FAIL trên `1cb6b4c` $\rightarrow$ **PASS**. |
| **3. FSM phân biệt thấy `track_id` RGB vs có dữ liệu điều khiển hợp lệ** | Khi `track_id` vẫn thấy trên RGB nhưng mất vai/depth liên tục, `NAVIGATING` duy trì vô thời hạn và `WAITING_FOR_PASSENGER` tự resume với dữ liệu lỗi. | Tách `last_locked_passenger_seen_mono_time` (RGB) và `last_valid_control_obs_mono_time` (đủ `position_valid` + `depth_valid`). Mất dữ liệu điều khiển $\ge 0.40\text{ s}$ chuyển `WAITING_FOR_PASSENGER` (`LOCKED_POSITION_INVALID_WAIT` / `LOCKED_DEPTH_INVALID_WAIT`), $\ge 1.20\text{ s}$ chuyển `ABORTING` (`CONTROL_DATA_TIMEOUT_ABORT`). Chỉ resume về `NAVIGATING` khi đủ cả hai hợp lệ. Chỉ cho phép vào ngoại lệ `final_xy_reached` khi `is_control_observation_fresh()` đang `True`. | `test_reg3_...` & `test_astra_pro_blind_zone.py`: FAIL trên `1cb6b4c` $\rightarrow$ **PASS**. |
| **4. Velocity Guard: out-of-order, heartbeat, `camera_ready`, hủy `cmd_vel` khi gate đóng** | (a) Frame cũ `1.05 s` đến sau frame lỗi `1.10 s` xóa cờ lỗi và mở chuyển động; (b) heartbeat `session_state` tự mở lại gate; (c) `camera_ready=False` không giữ trạng thái chặn; (d) `cmd_vel` nhận lúc gate đóng vẫn được lưu. | Tách `last_received_obs_stamp` (tăng đơn điệu cho mọi frame cùng `source_session_id` trước khi kiểm tra lỗi) và `last_valid_obs_stamp`. Khóa bền cờ `camera_ready=False` (kèm prefix `CAMERA_NOT_READY`) tới khi có frame mới với `camera_ready!=False` VÀ quan sát hợp lệ. `update_session_state()` không tự mở lại gate khi có lỗi observation hoặc đang `NAVIGATING` với gate đóng. `update_cmd_vel()` hủy bỏ ngay mọi lệnh nhận khi `is_gate_open=False`. | `test_reg4a_...`, `test_reg4b_...`, `test_reg4c_...`, `test_reg4d_...`, `test_astra_s_qos_readiness.py`: FAIL $\rightarrow$ **PASS**. |
| **5. Rà soát hình học polygon vùng thân** | Tứ giác lõm (concave/dart) hoặc cạnh hông suy biến (~1 px) vẫn vượt qua `_build_torso_polygon()`. | `multi_person_tracker.py::_build_torso_polygon()`: bổ sung kiểm tra 4 cạnh $\ge 4.0\text{ px}$ và 4 tích có hướng 2D cùng dấu chặt (`|cross_z| >= 1e-2`, đảm bảo tứ giác lồi chặt, không tự cắt, không thẳng hàng). Giữ nguyên `torso_shrink_ratio=0.20`, median và $\text{MAD} \le 0.25\text{ m}$. | `test_reg5_...`: FAIL trên `1cb6b4c` $\rightarrow$ **PASS**. |
| **6. Nav2 localization gate & `package.xml`** | Chỉ kiểm tra `can_transform` 1 lần; không có timeout cho service treo; không kiểm tra kích hoạt từng phần; thiếu `<exec_depend>` trong `package.xml`. | `nav2_localization_gate_node.py`: kiểm tra `lookup_transform` hữu hạn, tươi (`age <= tf_max_age_sec=1.0s`, hỗ trợ AMCL `transform_tolerance=1.0s` qua `tf_max_future_sec=2.0s`), liên tục qua `required_consecutive_tf_checks=3`; bảo vệ timeout `service_timeout_sec=20.0s` và bỏ callback muộn bằng `_request_id`; xác minh toàn stack qua `/lifecycle_manager_navigation/is_active` (`std_srvs/srv/Trigger`). Bổ sung đủ `<exec_depend>` (`tf2_ros`, `nav2_msgs`, `std_srvs`, `lifecycle_msgs`, `nav_msgs`, `visualization_msgs`, `nav2_common`, `nav2_bringup`) vào `src/person_tracking/package.xml`. | `test_reg6_...` (**PASS**) + kiểm chứng offline Nav2 thật `escort_navigation_real.launch.py` (**PASS**, xác nhận log `verified fresh and continuous` và `Verified Nav2 navigation lifecycle stack is fully active! Gate exiting cleanly`). |
| **7. Xác minh và sửa toàn bộ 66 ca FAIL nền của `airport_robot_voice`** | 66/135 ca FAIL trên `1cb6b4c`. | Phân loại thực nghiệm toàn bộ 66 ca: **(i) 64/66 ca** do các test mô phỏng đọc mặc định `config/places.json` (bản đồ thật `22_10_c7`) thay vì `config/places_sim.json`; **(ii) 1/66 ca** (`test_ui_contract.py`) do `admin_write_enabled` mặc định là `True` (`read_only=False`); **(iii) 1/66 ca** (`test_planner_resolution.py:487`) do wrapper `exec_with_plan_pub` ghi đè điểm cuối của path 2 điểm thay vì `append`, vô tình phá độ dài giả lập `4.2 m vs 9.8 m` sau khi `toilet_2` ở gần gốc hơn `toilet_1`. Đã bổ sung `**kwargs` cho `NavCommandNode`/`IntentNode`, tách tường minh fixture `places_sim.json` (cho test mô phỏng) và giữ nguyên `config/places.json` (test riêng ở `test_places_22_10_c7.py` + `TestRealMapPlacesSchema` trong `test_places.py`). | `pytest src/airport_robot_voice/test`: **137 passed, 0 failed** (từ 66 failed $\rightarrow$ 0 failed). |

### 13.2. Kết quả Build & Tổng hợp Kiểm thử sau đợt siết an toàn (`ROS_DOMAIN_ID=42`)

- **Build:**
  - `colcon build --packages-select airport_robot_voice --symlink-install`: **PASS** (`1.03s`, sau khi xóa symlink gãy cũ `places_22_10_c7.json` tồn dư trong `build/` & `install/`).
  - `colcon build --packages-select person_tracking --build-base build_tracking --install-base install_tracking --symlink-install`: **PASS** (`1.18s`).
- **Tổng hợp test tự động (offline/giả lập):**
  - `src/person_tracking/test/` (gồm `test_audit_regressions_1cb6b4c.py` + `test_report_design_redesign.py` + `test_t25_ros_runtime_stress.py`): **187 passed, 0 failed, 0 skipped**.
  - `src/airport_robot_voice/test/`: **137 passed, 0 failed, 0 skipped**.
  - **Tổng cộng toàn workspace:** **324 passed, 0 failed, 0 skipped**.
- **Kiểm chứng tích hợp offline `escort_navigation_real.launch.py` (`use_sim_time:=false`, `22_10_c7.yaml`):** **PASS** (AMCL `set_initial_pose=False`, `controller_server.use_sim_time=False`, 6 node điều hướng giữ `unconfigured [1]` trước `/initialpose`, tự lên `active [3]` và qua kiểm tra `is_active` sau `/initialpose`, `/cmd_vel` duy nhất do `/collision_monitor` phát, 0 node rò rỉ sau dọn dẹp).
- **Kiểm thử phần cứng thật (camera Astra thật, kê bánh & di chuyển tốc độ thấp):** vẫn **`NOT RUN`** (chờ xác nhận và thao tác trên robot thật của người vận hành).
---

## 14. Bổ sung xử lý mất luồng `/tracking/observation` trong giai đoạn căn hướng cuối (`final_xy_reached=True`, nền commit `13c7c5e`) (`CONFIRMED`)

### 14.1. Vấn đề tái hiện trên `13c7c5e`

- Trong `passenger_lock_manager.py::_update_watchdog()`, nhánh miễn trừ `FINAL_YAW_ALIGN_EXEMPT` nằm **trước** khối kiểm tra gián đoạn luồng observation thô (`stream_age = current_time_sec - last_observation_mono_time`), đồng thời nhánh `else` của `process_observation()` thoát sớm trước `_update_watchdog()`. Hệ quả: nếu camera/detector ngừng phát hoàn toàn khi `final_xy_reached=True`, FSM không chuyển `WAITING_FOR_PASSENGER` / `ABORTING`.
- Trong `velocity_guard.py`, `evaluate_motion_gate()` và `update_session_state()` chỉ kiểm tra cờ `self.camera_ready` mà chưa kiểm tra thời điểm nhận khung hình camera mới nhất (độc lập với thời điểm cuối thấy hành khách). Khi camera từng báo `camera_ready=True` rồi ngừng phát `/tracking/observation` trong khi `session_state` heartbeat và `cmd_vel` Nav2 tiếp tục, `VelocityGuard` vẫn cho qua `angular_z != 0` sau hơn 3 giây mất dữ liệu camera.

### 14.2. Chỉnh sửa tối thiểu đã áp dụng

1. **`src/person_tracking/person_tracking/passenger_lock_manager.py`:**
   - Đưa khối kiểm tra gián đoạn luồng observation thô (`stream_age >= 0.40s -> WAITING_FOR_PASSENGER / OBSERVATION_STALE_WAIT`, `stream_age >= 1.20s -> ABORTING / OBSERVATION_STALE_ABORT`) lên **trước** ngoại lệ `FINAL_YAW_ALIGN_EXEMPT` trong `_update_watchdog()`.
   - Trong `process_observation()`, lưu `prev_obs_mono` trước khi cập nhật `last_observation_mono_time` để bắt timeout gián đoạn luồng $\ge 1.20\text{ s}$ khi `final_xy_reached=True`, và không thoát sớm bỏ qua `_update_watchdog()` khi không thấy ứng viên.
2. **`src/person_tracking/person_tracking/velocity_guard.py`:**
   - Bổ sung `last_camera_frame_mono_time` (tách biệt hoàn toàn với `last_passenger_seen_mono_time`), chỉ cập nhật trong `update_observation()` khi nhận khung hình hợp lệ về `stamp`, khớp `source_session_id`, tăng đơn điệu `(sec, nanosec) > last_received_obs_stamp` và `camera_ready != False`. Heartbeat `session_state`, frame lặp, frame cũ hoặc sai nguồn **không** làm mới mốc này.
   - Bổ sung `_is_camera_stream_fresh(now_mono)` dùng ngưỡng timeout hiện hữu `passenger_timeout_sec = 0.40 s`.
   - Tại `update_session_state()` và nhánh `final_align` của `evaluate_motion_gate()`: yêu cầu `camera_ready` **VÀ** `_is_camera_stream_fresh(now_mono)` (`NO_OBSERVATION_STREAM` / `OBSERVATION_STREAM_STALE`), chặn toàn bộ chuyển động kể cả `angular_z` khi luồng observation gián đoạn/ngừng phát.
   - Phân biệt rõ 3 tình huống tại `final_xy_reached=True`:
     1. **Camera còn phát khung hình mới (`stream_age <= 0.40s`, `camera_ready=True`), hành khách ngoài FOV:** chặn tịnh tiến (`vx=0, vy=0`), cho phép xoay tại chỗ có giới hạn (`angular_z`, `ESCORT_FINAL_YAW_ALIGN_PASS`).
     2. **Camera báo `camera_ready=False`:** chặn toàn bộ chuyển động (`(0, 0, 0)`, `CAMERA_NOT_READY...`).
     3. **Luồng `/tracking/observation` gián đoạn hoặc ngừng phát (`stream_age > 0.40s`):** FSM chuyển `OBSERVATION_STALE_WAIT` ($\ge 0.40\text{ s}$) $\rightarrow$ `OBSERVATION_STALE_ABORT` ($\ge 1.20\text{ s}$); `VelocityGuard` chặn toàn bộ chuyển động (`(0, 0, 0)`, `OBSERVATION_STREAM_STALE`).
3. **Kiểm thử bổ sung & đồng bộ fixture:**
   - Thêm [test_stream_loss_final_align_13c7c5e.py](file:///home/thuytran/ws/src/person_tracking/test/test_stream_loss_final_align_13c7c5e.py): tái hiện `2/2 FAIL` trên `13c7c5e` trước sửa $\rightarrow$ `2/2 PASS` sau sửa.
   - Cập nhật 2 ca unit test `final_xy_reached` hiện có (`test_velocity_guard.py`, `test_edge_cases_0a71a7d.py`) truyền khung hình rỗng từ camera còn sống (`candidates=[], camera_ready=True`) để phân biệt đúng với trường hợp mất luồng camera.

### 14.3. Kết quả Build, Giải thích số lượng ca test & Tổng hợp kiểm thử (`ROS_DOMAIN_ID=42`)

- **Build (`person_tracking` $\rightarrow$ `/home/ws/install_tracking`):** **PASS** (`Finished <<< person_tracking [1.13s]`).
- **Giải thích chênh lệch số ca `187` vs `183` trước đó:**
  - Mốc commit `0a71a7d`: `181` (non-stress) + `6` (`test_t25_ros_runtime_stress.py`) = **187 ca**.
  - Mốc commit `13c7c5e`: thêm `2` ca biên mới (`test_edge_cases_0a71a7d.py`) $\rightarrow$ `181 + 2 = 183 ca` non-stress (lượt chạy nhanh khi đó bỏ qua `test_t25_ros_runtime_stress.py`; nếu chạy đủ cả 6 ca stress là `183 + 6 = 189 ca`).
  - Lượt chạy đầy đủ hiện tại: thêm `2` ca regression mới (`test_stream_loss_final_align_13c7c5e.py`) $\rightarrow$ `183 + 2 = 185 ca` non-stress + `6 ca` runtime stress = **191 ca** cho `person_tracking`.
- **Kết quả kiểm thử thực tế toàn workspace:**
  - `src/person_tracking/test/` (non-stress): **185 passed, 0 failed** (`26.45s`).
  - `src/person_tracking/test/test_t25_ros_runtime_stress.py`: **6 passed, 0 failed** (`33.71s`).
  - **Tổng `person_tracking`:** **191 passed, 0 failed, 0 skipped**.
  - `src/airport_robot_voice/test/`: **137 passed, 0 failed, 0 skipped** (`66.09s`).
  - **Tổng cộng toàn workspace (`ws`):** **328 passed, 0 failed, 0 skipped**.
- **Kiểm thử phần cứng thật (camera Astra thật, robot thật):** **`NOT RUN`**.

---

## 15. Thống nhất chuẩn hóa văn bản tiếng Việt trong NLU & Dọn dẹp Repository (nền commit `2dc6f88`) (`CONFIRMED`)

### 15.1. Commit nền trước khi chỉnh sửa

- **Repository:** `/home/thuytran/ws` (`thuytran05/ws`), nhánh `master`.
- **Commit nền (`HEAD`):** `2dc6f881908fe26702d05e931d0ffe94cc8637cc` (`dọn 1 số file rác`).
- **Working tree ban đầu:** sạch đối với file đang tracked; chỉ có thư mục untracked sẵn có `src/sllidar_ros2/` (driver LiDAR A1).
- **Phát hiện quan trọng trên nền `2dc6f88`:** commit `2dc6f88` đã xóa hai tệp rỗng bắt buộc của ROS 2 `ament_index` (`src/airport_robot_voice/resource/airport_robot_voice` và `src/person_tracking/resource/person_tracking`) cùng fixture kiểm thử `src/person_tracking/fixtures/synthetic_video.mp4`, khiến `get_package_share_directory("airport_robot_voice")` lỗi `PackageNotFoundError` ở `test_places_admin_crud_full_lifecycle` và làm `test_source_adapters.py::test_video_replay_adapter` bị `SKIP`. Cả hai marker `resource/` và `synthetic_video.mp4` (từ `2dc6f88~1`) đã được khôi phục và kiểm chứng.

### 15.2. Danh sách các file đã sửa / khôi phục / xóa

- **Sửa mã nguồn & test:**
  - `src/airport_robot_voice/airport_robot_voice/nlu.py`: thống nhất chuẩn hóa chỉ bỏ 5 dấu thanh, loại bỏ hoàn toàn nhánh ASCII riêng, đồng bộ trích xuất địa điểm theo ngữ cảnh, xử lý thận trọng phủ định (chống hiểu ngược `khong dung lai` / biến thể thiếu dấu Faster-Whisper, sửa lỗi dấu `đi tơi`) và tiền tố đổi đích (chống giáng `doi sang cong b2` thành `navigate`).
  - `src/airport_robot_voice/test/test_nlu.py`: bổ sung 14 ca unit/regression test mới phủ đủ Unicode NFC/NFD, 5 dấu thanh, bảo toàn 7 chữ cái tiếng Việt, không còn ký hiệu ASCII cũ, 17 câu nghiệp vụ cốt lõi, chống biến dạng từ trong `expand_spoken_codes`, tách biệt danh mục `22_10_c7`, va chạm `chờ`/`chớ`, và hồi quy phủ định/đổi đích thiếu dấu (`khong dung lai`, `doi sang cong b2`, `Đừng đi tới cổng B1`).
  - `src/person_tracking/test/test_report_design_redesign.py`: cập nhật kỳ vọng trong `test_case28_vietnamese_voice_nlu_real_catalog_22_10_c7` cho phù hợp với thiết kế bỏ bộ từ vựng ASCII riêng (kiểm tra cả câu bỏ dấu thanh giữ chữ tiếng Việt và câu hoàn toàn không dấu).
  - `.gitignore`: bổ sung `.pytest_cache/`, `*.pyo`, `build_tracking/`, `install_tracking/`, `log_tracking/`, `.voice-audio/`, `*.tmp`, `*.swp`, `*~`.
  - `src/.agent/person_tracking/REPORT_DESIGN_INTEGRATION.md`: bổ sung báo cáo Mục 15.
- **Khôi phục tệp ROS 2 `ament_index` marker (0 byte) & fixture kiểm thử từ `2dc6f88~1`:**
  - `src/airport_robot_voice/resource/airport_robot_voice`
  - `src/person_tracking/resource/person_tracking`
  - `src/person_tracking/fixtures/synthetic_video.mp4` (`60,570` bytes, `sha256: d998a1cda43eb1c4fdf16ef7f6fb0cbe476723354d0adbeb6de22f3d599fc56a`; xác minh qua `fixtures/metadata.json` là video tổng hợp 30 frame `640x480@15fps` `RGB_ONLY` phục vụ `test_video_replay_adapter`).
- **Xóa tệp backup thừa đã xác minh 0 tham chiếu (tracked):**
  - `src/ros2_astra_camera/astra_camera/agent/fps_diagnostic/synthetic_test/main.cpp.bak`

### 15.3. Các hàm, biến và nhánh xử lý đã loại bỏ khỏi `nlu.py`

Đã xác minh trước khi xóa rằng không có node hay module nào ngoài `nlu.py` tham chiếu các ký hiệu sau (mọi consumer ngoài chỉ import `NluEngine`):

- **Hàm cấp module đã xóa:** `strip_all()`, `clean_ascii()`, `is_accented()`, `tokenize_ascii()`, `content_words_ascii()`.
- **Hằng số cấp module đã xóa:** `STOPWORDS_ASCII`.
- **Thuộc tính / cache trên `NluEngine` và `intent` đã xóa:** `self.idf_ascii`, `it['_vocab_ascii']`, `it['_boost_ascii']`, biến `df_ascii`.
- **Tham số và nhánh rẽ đã xóa:** tham số `ascii_mode` trong `_word_weight()`, `_score_one()`, `score_intent()`, và nhánh chọn bộ từ vựng/IDF theo `is_accented(raw)` trong `match_intent()`.
- **Không** bổ sung cơ chế chủ động từ chối đầu vào không dấu.

### 15.4. Cách chuẩn hóa văn bản mới (thống nhất toàn NLU)

Hàm `clean(text)` (`strip_tones(normalize(text))`) áp dụng thống nhất 6 bước cho toàn bộ NLU (từ vựng, IDF, chấm điểm, cụm ưu tiên, trích xuất địa điểm, mã cổng, phủ định, đa đích, đổi đích):

1. Chuẩn hóa Unicode về dạng `NFC`.
2. Chuyển chữ hoa thành chữ thường.
3. Thay dấu câu và ký tự không phù hợp (`[^\w\s]|_`) bằng khoảng trắng.
4. Chuẩn hóa khoảng trắng liên tiếp.
5. Chỉ loại bỏ đúng 5 dấu thanh điệu tiếng Việt (`huyền 0x0300`, `sắc 0x0301`, `ngã 0x0303`, `hỏi 0x0309`, `nặng 0x0323`).
6. Giữ nguyên hoàn toàn các chữ cái `â`, `ă`, `ê`, `ô`, `ơ`, `ư` và `đ`.

Kiểm chứng trực tiếp 5 ví dụ bắt buộc (cả NFC và NFD đều khớp chính xác):
- `"Dẫn tôi đến cổng A3!"` $\rightarrow$ `"dân tôi đên công a3"`
- `"Đừng dẫn tôi"` $\rightarrow$ `"đưng dân tôi"`
- `"Dừng lại"` $\rightarrow$ `"dưng lai"`
- `"Cổng bê một"` $\rightarrow$ `"công bê môt"`
- `"Đổi sang cổng B2"` $\rightarrow$ `"đôi sang công b2"`

Văn bản gốc `raw` luôn được giữ nguyên trong kết quả trả về phục vụ log, hiển thị và truy vết; lọc `STOPWORDS` chỉ áp dụng cho xây dựng `_vocab` và tính điểm từ, không lọc trước khi kiểm tra phủ định, cụm ưu tiên, mã cổng hay đổi đích.

### 15.5. Quy tắc trích xuất địa điểm, phủ định và đổi đích sau khi sửa

- **Trích xuất địa điểm (`expand_spoken_codes`, `_build_alias_map`, `extract_all_targets`):**
  - Toàn bộ bảng `alias_map` được xây bằng `clean(str(name))`.
  - Mẫu mã cổng chuyển sang dạng bỏ dấu thanh: `(?:công|cưa|gate)?\s*([a-d])(\d{1,2})`, `(?:công|cưa|gate)\s+(\d{1,2})`, và mã ngoài tầm `(?:công|cưa|gate)?\s*([a-z])(\d{3,})`.
  - `expand_spoken_codes()` chỉ mở rộng chữ cái/số đọc bằng tiếng Việt (`bê` $\rightarrow$ `b`, `xê/cê` $\rightarrow$ `c`, `đê/dê` $\rightarrow$ `d`, `không/môt/hai/ba/bôn/tư/năm/lăm/sau/bay/tam/chin/mươi...`) **trong ngữ cảnh mã cổng** (sau tiền tố `công`/`cưa`/`gate` hoặc cặp chữ cái-số dương độc lập không chứa `đê`/`dê`/`không`), tránh hoàn toàn lỗi cũ làm biến dạng từ thông thường (`"từ"` $\not\rightarrow$ `"4"`, `"để"` $\not\rightarrow$ `"d"`, `"bay"` $\not\rightarrow$ `"7"`, `"không"` $\not\rightarrow$ `"0"`, `"à không"` $\not\rightarrow$ `"a0"`).
  - Giữ nguyên ranh giới từ `\b`, kiểm tra tồn tại danh mục, khử trùng lặp, phát hiện đa đích và ưu tiên điểm cụ thể hơn danh mục cha.
- **Nhận biết phủ định (`check_negation`):**
  - Chạy trên `norm = clean(raw)`, **không** khôi phục bộ từ vựng/IDF/chấm điểm ASCII riêng, chỉ mở dung sai chữ cái phụ (`ô/o`, `ư/u`, `â/a`, `ê/e`, `đ/d`) trong các cụm phủ định nhiều từ có rủi ro an toàn khi Faster-Whisper nhận dạng thiếu dấu hoặc đầu vào thiếu dấu:
    - Hủy chuyến (`cancel`): `kh[ôo]ng c[âa]n n[ưu]a`, `kh[ôo]ng [đd]i n[ưu]a`, `th[ôo]i kh[ôo]ng [đd]i`, `huy chuy[êe]n`, `huy nhi[êe]m vu`, `kh[ôo]ng c[âa]n d[âa]n`, `kh[ôo]ng c[âa]n`.
    - Phủ định dừng (`negated_pause`): `(kh[ôo]ng|đ[ưu]ng|dung|chơ)\s+(d[ưu]ng(?:\s+lai)?|đ[ưu]ng\s+lai|pause|chơ)` — chặn triệt để hồi quy `"khong dung lai"` / `"khong dừng lại"` / `"không dung lại"` biến thành `pause_robot`, trong khi vẫn giữ `"Dừng lại"` (`dưng lai`) và `"dung lai"` là `pause_robot`.
    - Phủ định dẫn đường (`negated_nav`): `(đ[ưu]ng|dung|kh[ôo]ng|chơ)\s+(d[âa]n|[đd][ưu]a|chi\s+[đd](?:ươ|uơ|ưo|uo)ng|[đd]i\s+t[ơo]i|[đd]i\s+[đd][êe]n|[đd]i\s+theo)` và `kh[ôo]ng\s+[đd]i` (đã sửa lỗi dấu sắc còn sót ở `đi tơi` cho `"Đừng đi tới cổng B1"`).
  - Phân tách chặt `"đừng"` (`đưng`) với `"dừng"` (`dưng`) ở vị trí từ phủ định, và giữ `"cho"` (`cho`) tách biệt hoàn toàn với `"chớ"`/`"chờ"` (`chơ`) để `"Cho tôi đến cổng B1"` không bao giờ bị chặn nhầm. Với cặp trùng `"chờ"`/`"chớ"` $\rightarrow$ `"chơ"` khi đi trực tiếp trước động từ dẫn đường/dừng (`"chơ dân..."`, `"chơ dưng lai"`), xử lý thận trọng như phủ định (`action=None`); các câu `"Chờ tôi"`, `"Chờ đã"` vẫn trả `pause_robot` (`action='pause'`).
- **Nhận biết đổi đích (`process`):**
  - Dùng `clean(raw)` với 7 cụm nhiều từ có dung sai chữ cái phụ (`[đd][ôo]i sang`, `[đd][ôo]i [đd]i[êe]m [đd][êe]n`, `chuy[êe]n sang`, `[đd][ôo]i [đd]ich`, `[đd][ôo]i h(?:ươ|uơ|ưo|uo)ng`, `[đd][ôo]i l[ôo] trinh`, `thay [đd][ôo]i [đd]i[êe]m [đd][êe]n`) chỉ áp dụng khi câu đã khớp `action == 'navigate'`. Nhờ đó `"doi sang cong b2"`, `"doi sang cổng B2"`, `"chuyen sang cổng B2"` giữ đúng `action='replace'`, `intent='replace_target'` thay vì bị giáng thành lệnh `navigate` thường.

### 15.6. Kết quả đối chứng NLU trước và sau khi sửa

Chạy cùng tập 76 câu kiểm thử trên cả 3 danh mục riêng biệt (`places_sim.json`, `places.json` (`22_10_c7`), `places_corridor.json`), không trộn địa điểm:

- **Toàn bộ 17 câu nghiệp vụ cốt lõi và toàn bộ các câu tiếng Việt có dấu / có dấu một phần / Unicode NFD:** **0 khác biệt** về `intent`, `action`, `target`, `category` và `score` giữa BEFORE và AFTER trên cả 3 danh mục (kết quả 100% đồng nhất; riêng `expand_spoken_codes` hết biến dạng từ `"từ"`, `"để"`, `"bay"`, `"không"`).
- **Hai trường hợp hồi quy đã được khắc phục hoàn toàn mà không khôi phục bộ từ vựng/IDF/chấm điểm ASCII:**
  - `"khong dung lai"`: **`negated_pause` (`action=None`, `score=90.0`)** — khớp hoàn toàn BEFORE, không còn kích hoạt ngược `pause_robot`.
  - `"doi sang cong b2"`: **`replace_target` (`action='replace'`, `target='gate_b2'`, `score=40.69`)** — giữ đúng hành động `replace`, không còn bị giáng thành `navigate` (`score` giảm từ `100.0` xuống `40.69` là hệ quả tự nhiên của việc bỏ boost/vocab ASCII riêng).
- **6 khác biệt còn lại giữa BEFORE và AFTER** đều nằm ở câu **không dấu ASCII thuần túy** (không có hành động ngược nghĩa nào):
  1. `"dan toi den cong a3"` (`sim`): BEFORE `guide_me` (`115.0`, `gate_a3`) $\rightarrow$ AFTER `guide_me` (`43.50`, `gate_a3`, vẫn `navigate` nhờ từ `a3` đạt IDF `3.079/7.079 = 43.5% >= 35%`).
  2. `"dan toi den cong b1"` (`sim` & `real`): BEFORE `guide_me` (`115.0`, `gate_b1`) $\rightarrow$ AFTER `guide_me` (`46.56`, `gate_b1`, vẫn `navigate`).
  3. `"dua toi den quay thong tin"` (`sim` & `real`): BEFORE `guide_me` (`105.0`, `info_desk`) $\rightarrow$ AFTER `unknown` (`31.77 < 35.0`, `action=None`) do chỉ khớp 1 từ `tin` không đủ ngưỡng 35%.
  4. `"nha ve sinh o dau"`: BEFORE `ask_toilet` (`115.0`) $\rightarrow$ AFTER `ask_toilet` (`100.0`, nhờ ví dụ không dấu sẵn có trong `intents.json`); trên `places_sim.json` vẫn `navigate` tới `category=toilet`, còn trên `places.json` (không định nghĩa `categories.toilet`, chỉ có `places.toilet_1` với alias có dấu) trả `place_not_found`.
  5. `"dung lai"`: BEFORE `pause_robot` (`110.0`) $\rightarrow$ AFTER `pause_robot` (`46.91`, vẫn `pause` nhờ từ `lai`).
  6. `"doi sang cong b2"`: BEFORE `replace_target` (`100.0`, `replace`, `gate_b2`) $\rightarrow$ AFTER `replace_target` (`40.69`, `replace`, `gate_b2` — giữ nguyên intent/action/target, chỉ khác điểm do không còn boost ASCII).

### 15.7. Bảng điểm đầy đủ 23 ý định cho `"Dẫn tôi đến cổng A3"` (danh mục `places_sim.json`)

- **Chuỗi sau chuẩn hóa (`clean`):** `"dân tôi đên công a3"`
- **Từ nội dung sau lọc `STOPWORDS` (`content_words`):** `['dân', 'công', 'a3']`
- **Trọng số IDF (`math.log((1 + 23) / (1 + df)) + 1.0`):** `dân = 2.386294` (`df=5`), `công = 3.079442` (`df=2`), `a3 = 3.079442` (`df=2`), tổng trọng số `= 8.545178`.
- **Đối chứng BEFORE vs AFTER:** **0 khác biệt** trên cả 23 ý định; ý định được chọn: **`guide_me` (`115.00`)**, `action = 'navigate'`, `target = 'gate_a3'`, `is_valid_target = True`.

| # | Ý định | Priority | Action | Từ khớp (`_vocab`) | Điểm cơ sở | Cụm ưu tiên khớp | Điểm sau boost |
|---|---|---|---|---|---:|---|---:|
| 1 | `greeting` | 1 | `None` | — | 0.00 | — | 0.00 |
| 2 | `thanks` | 1 | `None` | — | 0.00 | — | 0.00 |
| 3 | `goodbye` | 1 | `None` | — | 0.00 | — | 0.00 |
| 4 | `capability` | 1 | `help` | `dân` | 27.93 | — | 27.93 |
| 5 | `ask_gate_location` | 2 | `navigate` | `công`, `a3` | 72.07 | — | 72.07 |
| 6 | `ask_checkin` | 2 | `navigate` | `dân` | 27.93 | — | 27.93 |
| 7 | `ask_toilet` | 2 | `navigate` | — | 0.00 | — | 0.00 |
| 8 | `ask_food` | 2 | `navigate` | — | 0.00 | — | 0.00 |
| 9 | `ask_baggage` | 2 | `navigate` | — | 0.00 | — | 0.00 |
| 10 | `ask_info_desk` | 2 | `navigate` | — | 0.00 | — | 0.00 |
| 11 | `ask_atm` | 2 | `navigate` | — | 0.00 | — | 0.00 |
| 12 | `ask_security` | 2 | `navigate` | — | 0.00 | — | 0.00 |
| 13 | **`guide_me`** | **3** | **`navigate`** | **`dân`, `công`, `a3`** | **100.00** | **`dân tôi`, `dân tôi đên`** | **115.00** |
| 14 | `pause_robot` | 3 | `pause` | — | 0.00 | — | 0.00 |
| 15 | `resume_robot` | 3 | `resume` | — | 0.00 | — | 0.00 |
| 16 | `replace_target` | 2 | `replace` | — | 0.00 | — | 0.00 |
| 17 | `cancel_robot` | 3 | `cancel` | `dân` | 27.93 | — | 27.93 |
| 18 | `go_home` | 3 | `navigate` | — | 0.00 | — | 0.00 |
| 19 | `ask_status` | 3 | `status` | `dân` | 27.93 | — | 27.93 |
| 20 | `ask_wifi` | 1 | `None` | — | 0.00 | — | 0.00 |
| 21 | `ask_charging` | 1 | `None` | — | 0.00 | — | 0.00 |
| 22 | `ask_hours` | 1 | `None` | — | 0.00 | — | 0.00 |
| 23 | `ask_time` | 1 | `None` | — | 0.00 | — | 0.00 |

### 15.8. Danh sách test mới và test được cập nhật

- **14 test mới bổ sung trong `src/airport_robot_voice/test/test_nlu.py`:**
  1. `TestNluReplaceDestination::test_all_seven_replace_prefixes`: kiểm chứng cả 7 tiền tố đổi đích theo chuẩn hóa bỏ dấu thanh.
  2. `TestUnifiedNormalizationAndNoAsciiPath::test_required_normalization_examples`: xác minh 5 ví dụ chuẩn hóa bắt buộc (NFC & NFD).
  3. `TestUnifiedNormalizationAndNoAsciiPath::test_unicode_nfc_nfd_case_punctuation_whitespace`: kiểm tra NFC/NFD, hoa/thường, dấu câu, `_`, khoảng trắng thừa.
  4. `TestUnifiedNormalizationAndNoAsciiPath::test_all_five_tones_stripped_and_seven_vietnamese_letters_preserved`: quét toàn bộ 134 biến thể chữ-dấu tiếng Việt (hoa/thường, NFC/NFD).
  5. `TestUnifiedNormalizationAndNoAsciiPath::test_empty_punctuation_and_stopwords_only`: kiểm tra câu rỗng, chỉ dấu câu, chỉ stopwords (`score=0.0`, `unknown`).
  6. `TestUnifiedNormalizationAndNoAsciiPath::test_ascii_only_symbols_and_caches_removed`: xác minh các ký hiệu/cache ASCII cũ đã bị gỡ bỏ hoàn toàn.
  7. `TestUnifiedNormalizationAndNoAsciiPath::test_partial_accented_and_unaccented_without_dedicated_ascii_mode`: kiểm tra câu có dấu một phần vẫn chạy và câu hoàn toàn không dấu không còn bộ từ vựng ASCII riêng.
  8. `TestUnifiedNluBusinessAndRegressions::test_all_required_business_utterances_sim`: xác minh đầy đủ 17 câu nghiệp vụ mẫu trên `places_sim.json`.
  9. `TestUnifiedNluBusinessAndRegressions::test_dung_vs_dung_and_cho_tone_collisions`: xác minh tách biệt `đừng`/`dừng`, `cho`/`chờ`/`chớ` và xử lý thận trọng cặp trùng `chơ dân` / `chơ dưng lai`.
  10. `TestUnifiedNluBusinessAndRegressions::test_spoken_code_expansion_does_not_corrupt_regular_words`: hồi quy bảo vệ `"từ"`, `"để"`, `"máy bay"`, `"à không"` không bị biến dạng trong `expand_spoken_codes()`.
  11. `TestUnifiedNluBusinessAndRegressions::test_repeated_same_target_and_specific_with_category`: một đích nhắc lại nhiều lần không báo mơ hồ; điểm cụ thể ưu tiên hơn danh mục cha.
  12. `TestUnifiedNluBusinessAndRegressions::test_raw_text_preserved_and_a3_score_consistency`: giữ nguyên `raw` và kiểm chứng điểm `115.0` của `"Dẫn tôi đến cổng A3!"`.
  13. `TestUnifiedNluBusinessAndRegressions::test_real_catalog_22_10_c7_isolated`: kiểm chứng NLU trên danh mục xe thật `places.json` (`22_10_c7`) tách biệt với `places_sim.json`.
  14. `TestUnifiedNluBusinessAndRegressions::test_missing_diacritics_negation_and_replace_regressions`: kiểm chứng hồi quy cho `"khong dung lai"`, `"doi sang cong b2"`, các biến thể thiếu dấu Faster-Whisper (`khong dừng lại`, `không dung lại`, `khong dẫn tôi...`, `đừng dan tôi...`, `Đừng đi tới cổng B1`, `doi sang cổng B2`, `chuyen sang cổng B2`) và xác nhận không có bộ từ vựng/IDF ASCII riêng.
- **1 test được cập nhật:**
  - `src/person_tracking/test/test_report_design_redesign.py::test_case28_vietnamese_voice_nlu_real_catalog_22_10_c7`: giữ nguyên câu kiểm tra `"dua toi den quay thong tin"` với kỳ vọng mới (`unknown`, `action=None`) theo thiết kế bỏ bộ từ vựng ASCII riêng, đồng thời bổ sung kiểm tra câu bỏ dấu thanh giữ chữ tiếng Việt `"đưa tôi đên quây thông tin"` $\rightarrow$ `navigate` / `info_desk`.

### 15.9. Kết quả kiểm thử trước và sau khi sửa (`ROS_DOMAIN_ID=42`, sau dọn dẹp & đợt bổ sung)

| Bộ kiểm thử | BEFORE (`2dc6f88`) | AFTER (cuối cùng) | Chênh lệch & giải thích |
|---|---:|---:|---|
| `src/airport_robot_voice/test` | 136 PASS, 1 FAIL, 0 SKIP (137) | **151 PASS, 0 FAIL, 0 SKIP (151)** | `+14` ca test NLU mới (gồm hồi quy `khong dung lai` & `doi sang cong b2`); `1 FAIL` nền (`test_places_admin_crud_full_lifecycle`) chuyển sang `PASS` sau khi khôi phục marker `resource/airport_robot_voice`. |
| `src/person_tracking/test` (non-stress) | 184 PASS, 0 FAIL, 1 SKIP (185) | **185 PASS, 0 FAIL, 0 SKIP (185)** | `1 SKIP` nền (`test_source_adapters.py::test_video_replay_adapter`) chuyển sang **`PASS`** sau khi khôi phục `fixtures/synthetic_video.mp4` từ `2dc6f88~1`. |
| `src/person_tracking/test/test_t25_ros_runtime_stress.py` | 6 PASS, 0 FAIL, 0 SKIP (6) | **6 PASS, 0 FAIL, 0 SKIP (6)** | Giữ nguyên 6/6 PASS (`33.72s`). |
| **Tổng cộng 2 package (`airport_robot_voice` + `person_tracking`)** | **326 PASS, 1 FAIL, 1 SKIP (328)** | **342 PASS, 0 FAIL, 0 SKIP (342)** | Tăng `+14` ca test mới, sửa `1 FAIL` nền và `1 SKIP` nền $\rightarrow$ **0 FAIL, 0 SKIP**. Các package khác trong `ws` (`linorobot2`, `teleop_pkg`, `ros2_astra_camera`, `sllidar_ros2`) không thuộc phạm vi chạy pytest đợt này (`NOT RUN`). |

### 15.10. Kết quả Build (ROS 2 Jazzy Container `/home/ws`)

- Trước build đã gỡ 4 symlink gãy tồn dư từ commit `2dc6f88`, khôi phục 2 marker `resource/<pkg>` bắt buộc và khôi phục `fixtures/synthetic_video.mp4`.
- `colcon build --packages-select airport_robot_voice --symlink-install`: **`PASS`** (`1.09s`), `ros2 pkg prefix airport_robot_voice` $\rightarrow$ `/home/ws/install/airport_robot_voice`.
- `colcon build --packages-select person_tracking --build-base build_tracking --install-base install_tracking --symlink-install`: **`PASS`** (`1.07s`), `ros2 pkg prefix person_tracking` $\rightarrow$ `/home/ws/install_tracking/person_tracking`.
- Xác minh import `airport_robot_voice.nlu`, `intent_node`, `nav_command_node`: **`PASS`**; `grep` xác nhận 0 tham chiếu tới ký hiệu ASCII cũ trong mã nguồn chạy (chỉ còn kiểm tra phủ định trong `test_nlu.py`).

### 15.11. Danh sách file / thư mục đã dọn dẹp và lý do (18 mục)

- **Thư mục colcon build/install/log lồng sai vị trí trong `src/` (6 thư mục untracked, ~18.5 MB):** `src/build/`, `src/install/`, `src/log/`, `src/linorobot2/build/`, `src/linorobot2/install/`, `src/linorobot2/log/` — sản phẩm build nhầm vị trí từ tháng 10–11/2026, không thuộc overlay hoạt động (`/home/ws/install`, `/home/ws/install_tracking`), 0 thành phần phụ thuộc.
- **Thư mục build tạm của công cụ chẩn đoán FPS Astra (1 thư mục untracked, 1.5 MB):** `src/ros2_astra_camera/astra_camera/agent/fps_diagnostic/synthetic_test/build/` — sản phẩm CMake tạm (vẫn giữ `CMakeLists.txt` và `main.cpp`).
- **Tệp backup nguồn thừa của công cụ chẩn đoán FPS Astra (1 tệp tracked, 4 KB):** `src/ros2_astra_camera/astra_camera/agent/fps_diagnostic/synthetic_test/main.cpp.bak` — bản sao `.bak` lỗi thời, 0 tham chiếu toàn repo.
- **Thư mục cache Python & pytest trong `src/` (10 thư mục untracked/gitignored):** `src/.pytest_cache/`, `src/airport_robot_voice/.pytest_cache/`, `src/airport_robot_voice/airport_robot_voice/__pycache__/`, `src/airport_robot_voice/test/__pycache__/`, `src/person_tracking/.pytest_cache/`, `src/person_tracking/__pycache__/`, `src/person_tracking/launch/__pycache__/`, `src/person_tracking/person_tracking/__pycache__/`, `src/person_tracking/test/__pycache__/`, `src/teleop_pkg/teleop_pkg/__pycache__/` — cache cũ (gồm cả `cpython-310` lẫn `cpython-312`), xóa an toàn.

### 15.12. Danh sách file chưa xóa do chưa đủ căn cứ (giữ nguyên để người dùng quyết định)

| Đường dẫn | Vai trò | Lý do giữ nguyên |
|---|---|---|
| `src/linorobot2/linorobot2_navigation/config/navigation.yaml.dwb.bak` | Bản sao cấu hình Nav2 DWB từng chạy tốt trên xe thật | Hữu ích để đối chiếu/rollback khi thử nghiệm xe thật hoặc viết báo cáo Đồ án II. |
| `src/linorobot2/linorobot2_navigation/maps/22_10_c7_backup.pgm`, `.yaml` | Bản đồ thật `22_10_c7` trước khi xoay | Người dùng đã yêu cầu giữ làm bản backup. |
| `voice-test.wav` (root) | File WAV mẫu thử âm thanh 120 KB | Có thể là mẫu giọng người dùng thu sẵn để test STT thủ công. |
| `kiem_tra_bringup.py` (root) | Script kiểm tra log bringup xe thật | Công cụ chẩn đoán phần cứng cá nhân của người dùng. |
| `src/sllidar_ros2/` | Driver LiDAR A1 (repo Git lồng bên thứ ba: `https://github.com/Slamtec/sllidar_ros2.git`, nhánh `main` @ `3430009`) | Xuất hiện ở trạng thái untracked vì được `git clone` trực tiếp vào `src/` (có `.git` riêng từ 26/11/2026), `ws` không có `.gitmodules`, chưa từng track và không bỏ qua trong `.gitignore`. Package đang được dùng trong `/home/ws/install/sllidar_ros2` cho robot thật nên giữ nguyên (không xóa, không ghi đè, không đưa vào commit của `ws`). |
| `.voice-audio/` | Thư mục mount Unix socket PulseAudio cho Dev Container | Được tham chiếu trực tiếp trong `src/.agent/COMMANDS_VOICE.md`. |
| `src/.agent/CLEANUP_REPORT.md`, `src/.agent/CODE_AUDIT_REPORT.md` | Báo cáo rà soát/dọn dẹp các đợt trước | Có thể còn giá trị truy vết lịch sử báo cáo; giữ để người dùng quyết định lưu hay gỡ. |
| `src/person_tracking/test/verify_*.py`, `execute_*.sh`, `benchmark_*.py` | Script kiểm chứng/benchmark tích hợp | Không thuộc nhóm chắc chắn thừa; dùng cho kiểm thử Gazebo/xe thật và tái hiện số liệu báo cáo. |

### 15.13. Các giới hạn và vấn đề còn tồn tại

1. **Va chạm ngữ nghĩa sau khi bỏ dấu thanh (`chờ` vs `chớ` $\rightarrow$ `chơ`):** Hai câu trái nghĩa như `"Chớ dẫn tôi đến cổng B1"` và `"Chờ dẫn tôi đến cổng B1"` (hoặc `"Chớ dừng lại"` và `"Chờ dừng lại"`) cùng chuẩn hóa thành `"chơ dân..."` / `"chơ dưng lai"`. NLU xử lý thận trọng theo nhánh phủ định (`action=None`) để tuyệt đối không tự phát lệnh điều hướng hoặc dừng ngoài ý muốn; các câu tạm dừng tự nhiên như `"Chờ tôi"`, `"Chờ đã"` vẫn trả `pause_robot` chính xác.
2. **Đầu vào gõ tay hoàn toàn không dấu:** Sau khi bỏ bộ từ vựng/IDF/chấm điểm ASCII riêng (ưu tiên đầu vào tiếng Việt có dấu từ Faster-Whisper), các câu hoàn toàn không dấu không có từ khóa khớp đủ ngưỡng (như `"dua toi den quay thong tin"`) sẽ trả `unknown` (`action=None`); các câu phủ định nguy hiểm (`khong dung lai`, `khong can nua`, `dung dan toi...`) và tiền tố đổi đích (`doi sang cong b2`) đã được bảo vệ thận trọng nên không gây hành động trái ngược.
3. **Trạng thái `src/sllidar_ros2/`:** Là repo Git lồng (`Slamtec/sllidar_ros2`, commit `3430009`) không khai báo submodule và không có trong `.gitignore`, nên luôn hiện `?? src/sllidar_ros2/` trong `git status`; giữ nguyên để người dùng tự quyết định cách quản lý (submodule hoặc `.gitignore`).

### 15.14. Phạm vi thay đổi trên nền `b6159cb`

- **Phạm vi commit bổ sung trên nền `b6159cb`:** sửa `src/airport_robot_voice/airport_robot_voice/nlu.py`, `src/airport_robot_voice/test/test_nlu.py`, `src/.agent/person_tracking/REPORT_DESIGN_INTEGRATION.md`; khôi phục `src/person_tracking/fixtures/synthetic_video.mp4` (từ `2dc6f88~1`). Hai marker `resource/airport_robot_voice` và `resource/person_tracking` đã được giữ nguyên trong `b6159cb`; không đưa `src/sllidar_ros2/` vào commit.

### 15.15. Trạng thái kiểm thử phần cứng

- **Kiểm thử phần cứng thật (robot thật, camera Astra thật, phát lệnh chuyển động):** **`NOT RUN`** (chỉ thực hiện unit/integration/stress test trong container ROS 2 Jazzy trên `ROS_DOMAIN_ID=42`).

---

## 16. Hoàn thiện cơ chế xử lý phủ định cho 5 nhóm lệnh hành động (nền commit `819d7e2`) (`CONFIRMED`)

### 16.1. Tóm tắt thay đổi

- **Commit nền:** `819d7e21b0519f36301d0a6569b44ff1b6b0019e` (`fix(voice): xử lý hồi quy NLU và khôi phục fixture kiểm thử`).
- **Tệp chỉnh sửa:** `src/airport_robot_voice/airport_robot_voice/nlu.py` và `src/airport_robot_voice/test/test_nlu.py` (không thay đổi phương pháp chuẩn hóa thống nhất `clean()`, bộ từ vựng `_vocab`, công thức IDF, công thức tính điểm/boost, ngưỡng `35.0`, khoảng ưu tiên `10.0` và 23 ý định trong `intents.json`).

### 16.2. Quy tắc xử lý phủ định & ngữ nghĩa `action=None`

`check_negation(raw)` hoạt động trên `norm = clean(raw)` theo 6 mức ưu tiên chặt chẽ (không chặn máy móc mọi câu chứa `"không"`):

1. **`negated_cancel`** (xét **trước** `cancel`): bắt `"đừng/không/chớ/không muốn/không cần hủy [chuyến/nhiệm vụ/đi]"` để câu như `"Đừng hủy chuyến."` không bị regex `huy chuyên` kích hoạt thành lệnh hủy.
2. **`negated_replace`** (xét **trước** `cancel`): bắt `"đừng/không/chớ/không muốn/không cần đổi/chuyển/thay đổi [sang/điểm đến/đích/hướng/lộ trình/nữa]"` để `"Đừng đổi sang cổng B2."`, `"Không đổi sang cổng B2."`, `"Thôi không đổi nữa"` không kích hoạt `replace` hoặc `cancel`.
3. **`negated_resume`**: bắt `"đừng/không/chớ/không muốn/không cần tiếp tục / đi tiếp"`.
4. **`negated_pause`**: bắt `"không/đừng/chớ/không muốn/không cần dừng [lại] / đứng lại / tạm dừng / pause / chờ / đợi"` (gồm cả biến thể thiếu dấu `"khong dung lai"`), đồng thời giữ tách biệt `"dưng"` với `"đưng"` và `"cho"` với `"chơ"`.
5. **`cancel` hợp lệ**: giữ nguyên các lệnh hủy hợp lệ (`"không cần nữa"`, `"không đi nữa"`, `"thôi không đi"`, `"hủy chuyến"`, `"hủy nhiệm vụ"`, `"không cần dẫn"`, `"không cần"` ngoại trừ `"không cần đến/tới/về..."`).
6. **`negated_nav`**: bắt phủ định dẫn đường (`"không muốn đến/đi/tới..."`, `"đừng/không đến/tới/về trạm sạc..."`, `"đừng/không/chớ dẫn/đưa/chỉ đường/đi tới/đi đến/đi theo"`) và các cụm dừng/ngừng dẫn đường mơ hồ (`"dừng/ngừng/thôi dẫn/đưa/chỉ đường..."` như `"Dừng dẫn tôi đến cổng A3."`).

- **Ý nghĩa của `action=None`:** Mọi nhánh `negated_*` trả về `action=None`, `is_valid_target=False` cùng phản hồi yêu cầu hành khách xác nhận lại. **`action=None` nghĩa là không phát yêu cầu hành động mới tới bộ điều phối nhiệm vụ, KHÔNG đồng nghĩa với việc dừng hay hủy nhiệm vụ đang thực hiện** — robot giữ nguyên trạng thái vận hành hiện tại cho đến khi hành khách xác nhận lệnh rõ ràng.

### 16.3. Kết quả đối chứng BEFORE (`819d7e2`) vs AFTER

| Câu kiểm tra | BEFORE (`819d7e2`) | AFTER |
|---|---|---|
| `"Đừng đổi sang cổng B2."` | `replace_target` / `replace` (`gate_b2`) | `negated_replace` / `None` (yêu cầu xác nhận) |
| `"Không đổi sang cổng B2."` | `replace_target` / `replace` (`gate_b2`) | `negated_replace` / `None` (yêu cầu xác nhận) |
| `"Đừng hủy chuyến."` | `cancel_robot` / `cancel` | `negated_cancel` / `None` (yêu cầu xác nhận) |
| `"Đừng tiếp tục."` | `resume_robot` / `resume` | `negated_resume` / `None` (yêu cầu xác nhận) |
| `"Không muốn đến cổng A3."` | `guide_me` / `navigate` (`gate_a3`) | `negated_nav` / `None` (yêu cầu xác nhận) |
| `"Dừng dẫn tôi đến cổng A3."` | `guide_me` / `navigate` (`gate_a3`) | `negated_nav` / `None` (yêu cầu xác nhận) |

- **Đối chứng mở rộng & khẳng định:** Đã bổ sung `test_five_action_negations_and_affirmative_counterparts` trong `src/airport_robot_voice/test/test_nlu.py` kiểm tra đủ 6 câu trên, 29 câu phủ định mở rộng ở cả 5 nhóm hành động và 24 câu khẳng định/câu hỏi chứa `"không"` (`"Không cần nữa"`, `"Hủy chuyến"`, `"Đổi sang cổng B2"`, `"Dừng lại"`, `"Đi tiếp"`, `"Dẫn tôi đến cổng A3"`, `"Có wifi không"`, `"Có chỗ nào bán đồ ăn không"`, ...). Xác minh **0 false positive** trên toàn bộ câu ví dụ của 23 ý định trong `intents.json`.

### 16.4. Kết quả build, kiểm thử (`ROS_DOMAIN_ID=42`) & phạm vi / giới hạn

- **Build:** `colcon build --packages-select airport_robot_voice --symlink-install` $\rightarrow$ **`PASS`** (`1.04s`).
- **Kết quả kiểm thử 2 package đã chạy:**
  - `src/airport_robot_voice/test`: **`152 PASS, 0 FAIL, 0 SKIP`** (`66.82s`, tăng `+1` test mới so với `151`).
  - `src/person_tracking/test` (non-stress): **`185 PASS, 0 FAIL, 0 SKIP`** (`25.93s`).
  - `src/person_tracking/test/test_t25_ros_runtime_stress.py`: **`6 PASS, 0 FAIL, 0 SKIP`** (`33.74s`).
  - **Tổng 2 package (`airport_robot_voice` + `person_tracking`):** **`343 PASS, 0 FAIL, 0 SKIP`**.
- **Phạm vi chưa chạy (`NOT RUN`):** Các package khác trong `ws` (`linorobot2`, `teleop_pkg`, `ros2_astra_camera`, `sllidar_ros2`) và **kiểm thử phần cứng thật** đều ở trạng thái **`NOT RUN`**.
- **Giới hạn của cơ chế nhận biết phủ định dựa trên mẫu câu:**
  1. Dựa trên quy tắc/biểu thức chính quy cục bộ quanh cụm từ phủ định và động từ hành động nên không phân tích cú pháp đầy đủ cho phủ định tách xa động từ (ví dụ nhiều mệnh đề xen giữa), phủ định kép hoặc cách nói khẩu ngữ/ẩn dụ ngoài bộ mẫu đã định nghĩa.
  2. Các câu chứa hàm ý phủ định nhưng không dùng từ khóa trong tập mẫu vẫn phụ thuộc vào điểm ngưỡng `35.0` và có thể cần hành khách nói lại rõ ràng.
  3. Cặp đồng dạng sau bỏ dấu thanh `"chờ"` / `"chớ"` $\rightarrow$ `"chơ"` trước động từ hành động tiếp tục được xử lý thận trọng theo nhánh phủ định (`action=None`, yêu cầu xác nhận).


---

## 16. Rà soát Tổng thể, Đơn giản hóa NLU, Tạm dừng/Tiếp tục Escort và Thống nhất Workspace ROS 2 (2026-12-22)

- **Commit nền:** `19477de2d6fce70ba0415f742066b990c23a95aa` (`test(nlu): khảo sát tham số so khớp gần đúng bằng SequenceMatcher`)
- **Overlay build & kiểm thử mới (đã thống nhất):** `/opt/ros/jazzy/setup.bash` + `/home/ws/install/setup.bash` (`ROS_DOMAIN_ID=42`, đã gỡ bỏ hoàn toàn `build_tracking/`, `install_tracking/`, `log_tracking/`).
- **Trạng thái Git:** Thay đổi đang giữ tại working tree chờ người dùng kiểm tra (**CHƯA commit, CHƯA push**).
- **Trạng thái Giai đoạn 2 (tham số chấm điểm NLU):** **CHƯA áp dụng vào `nlu.py` / `intents.json`** — chờ người dùng phê duyệt phương án khuyến nghị trước khi chỉnh mã nguồn sản phẩm.

### 16.1. Giai đoạn 1 — Loại bỏ `difflib.SequenceMatcher` khỏi `nlu.py` (`CONFIRMED`)

- **Thay đổi trong `src/airport_robot_voice/airport_robot_voice/nlu.py`:**
  - Xóa `import difflib`, xóa phương thức `_in_vocab()`, loại bỏ các ngưỡng so khớp gần đúng (`len >= 5`, `abs(len(w)-len(v)) <= 2`, `ratio >= 0.88`).
  - Trong `_score_one(words, vocab)`: chỉ so khớp chính xác `if w in vocab` sau chuẩn hóa tiếng Việt thống nhất (NFC, chữ thường, bỏ dấu câu, chỉ bỏ 5 dấu thanh, giữ `â, ă, ê, ô, ơ, ư, đ`).
  - Bảo toàn nguyên vẹn: bộ từ vựng thống nhất, công thức IDF, trích xuất mã cổng/địa điểm, quy tắc phủ định/hủy/đổi đích/nhiều điểm đến, 23 ý định và mọi ngưỡng hiện tại.
- **Đối chứng BEFORE (`(5, 2, 0.88)`) vs AFTER (`EXACT_ONLY`) trên tập 400 câu của commit `19477de`:**
  - Tập câu sạch đúng chính tả (`100` câu): **0 câu bị giảm** (`100%` bảo toàn).
  - Tập 4 mẫu nhận dạng giọng nói Faster-Whisper thực tế (`faster_whisper_verification.log:L487-L490`): **4/4 giữ nguyên** (`0` câu bị giảm).
  - Tập biến thể lỗi ký tự nhân tạo (`150` câu thiếu/thừa/sai ký tự): **18 câu không còn khớp** (`8` câu `dev`: `U101, U102, U103, U151, U152, U153, U163, U173`; `10` câu `test`: `U105, U110, U130, U155, U159, U160, U162, U205, U210, U230`), trong đó `15/18` câu là lỗi gõ từ mượn tiếng Anh (`checkin`, `toilet`, `wifi`, `lounge`) và `3/18` câu là lặp ký tự tiếng Việt — minh chứng trung thực cho quyết định ưu tiên độ đơn giản và khả năng giải thích khi đầu vào chính là giọng nói Faster-Whisper.

### 16.2. Giai đoạn 2 — Khảo sát Công thức Cộng điểm, Ngưỡng và Priority (`CONFIRMED` — Chờ Phê duyệt)

- **Thư mục thực nghiệm tự khép kín:** `src/airport_robot_voice/experiments/nlu_scoring_eval/`
  - `build_scoring_dataset.py` (`SEED=2026`) sinh `dataset_voice_23intents.json` (`364` câu: `254 dev` / `110 test`, phủ 23/23 ý định, không rò rỉ biến thể) và `dataset_real_22_10_c7.json` (`80` câu cho bản đồ thật `places.json` — `22_10_c7`).
  - `run_scoring_survey.py` khảo sát `160` cấu hình Stage 1 (`A/B/C/D × 10 ngưỡng 25..80`) + `30` cấu hình Stage 2 (`noprio`, `pm ∈ {0, 5, 10, 15}`), xuất `stage1_formula_threshold.csv`, `stage2_priority_ablation.csv`, `summary.json`, `plot_scoring_survey.png` và `REPORT_NLU_SCORING_EXPERIMENT.md`.
- **Nguyên nhân gốc 3 câu OOS bị hiểu nhầm ở cấu hình hiện tại (`B(90,5)_th35_pm10`):**
  1. `"Huy hiệu này đẹp thật đấy"` $\rightarrow$ `cancel_robot` (`cancel`, `95.0`): cụm boost 1 từ `"huy"` cộng với hàm sàn $\max(S_{\text{base}}, 90) + 5\cdot 1 = 95.0$.
  2. `"Kể cho tôi một câu chuyện cười đi"` $\rightarrow$ `cancel_robot` (`cancel`, `46.1`): `"chuyện"` $\to$ `"chuyên"` trùng `"chuyến"` trong `cancel_robot`, vượt ngưỡng thấp `35.0`.
  3. `"Khách sạn nào gần đây giá rẻ"` $\rightarrow$ `place_not_found` (từ `ask_toilet`, `46.6`): `"gần"` $\to$ `"gân"` ($df=1$, $\text{IDF}=3.485$) vượt ngưỡng `35.0`.
- **So sánh Biên Pareto (phân tách hành động chuyển động sai `wm` và hành động thông tin sai `wi`):**

| Cấu hình | DEV Exact (`254`) | DEV Valid (`156`) | DEV FAR_OOS | DEV `wm` | TEST Exact (`110`) | TEST FAR_OOS | TEST `wm` | REAL `22_10_c7` (`80`) | REAL FAR_OOS | REAL `wm` | 3 câu OOS ví dụ |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---|
| `B(90,5)_th35_pm10` (Hiện tại) | 75.20% | 97.44% | **38.78%** | 34 | 74.55% | **33.33%** | 13 | 87.50% | **43.75%** | 6 | 0/3 đúng |
| `A(0,0)_th60_pm10` (Không boost) | 91.34% | 89.74% | 4.08% | 6 | 89.09% | 0.00% | 1 | 90.00% | 6.25% | 1 | 3/3 đúng |
| `D(0,20)_th70_pm10` ($L \ge 2$) | 95.67% | 94.87% | 2.04% | 4 | 96.36% | 0.00% | 0 | 92.50% | 6.25% | 1 | 3/3 đúng (nhưng tụt lệnh đơn từ `"Đổi sang cổng B2"`) |
| `B(90,5)_th70_pm10` (Chỉ nâng ngưỡng) | 96.85% | 97.44% | 3.06% | 4 | 94.55% | 0.00% | 0 | 96.25% | 12.50% | 2 | 2/3 đúng (vẫn lỗi `"Huy hiệu..."` `95.0`) |
| **`C(0,15)_th70_pm10` (Khuyến nghị)** | **96.06%** | **95.51%** | **2.04%** | **4** | **95.45%** | **0.00%** | **0** | **95.00%** | **6.25%** | **1** | **3/3 đúng** |
| `C(0,20)_th80_pm10` (Siết tối đa) | 94.49% | 91.67% | **0.00%** | 2 | 95.45% | **0.00%** | 0 | 95.00% | **0.00%** | 0 | 3/3 đúng (nhưng từ chối `"Tôi muốn đến cổng B3"` `75.5`) |

- **Khuyến nghị trình duyệt (CHƯA áp dụng vào `nlu.py`):** **`C(0,15)_th70_pm10`** ($S_{\text{new}} = S_{\text{base}} + 15L$, `threshold = 70.0`, giữ `priority = True` với `priority_margin = 10.0`). Bỏ được hàm sàn `max(S_base, 90)`, giải quyết cả 3 câu OOS ví dụ, giảm `FAR_OOS` từ `33–44%` xuống `0–6.25%` trong khi giữ độ phủ câu hợp lệ `95.3–95.6%` trên cả 3 tập.

### 16.3. Giai đoạn 3 — Tạm dừng Chủ động (`PAUSED`) và Tiếp tục (`RESUME`) trong Chế độ Escort (`CONFIRMED`)

- **Phân tách rõ hai cơ chế dừng:**
  - **Dừng tự động (`WAITING_FOR_PASSENGER` / `auto_stop_active=True`):** phát sinh bởi khoảng cách, mất quan sát ngắn hạn, lỗi depth/position/camera hoặc Velocity Guard; tự tiếp tục khi điều kiện hồi phục **nếu không có tạm dừng chủ động**.
  - **Tạm dừng chủ động (`TrackingState.PAUSED`, `user_paused=True`, `MissionState.PAUSED`):** phát sinh bởi lệnh người dùng (`pause`); hủy goal Nav2 hiện hành nhưng **bảo toàn** `session_id`, `mission_id`, đích đến, đóng motion gate của `VelocityGuard` (`GATE_CLOSED_PAUSED` $\rightarrow$ `(0.0, 0.0, 0.0)`), chặn manual teleop, và **tuyệt đối không tự chạy lại** khi hành khách bước lại gần hay quay lại FOV.
  - **Đồng tồn tại:** `PassengerLockManager` duy trì độc lập `user_paused` và `auto_stop_active`/`auto_stop_reason`; gỡ một nguyên nhân không gỡ nguyên nhân còn lại.
- **Điều kiện bắt buộc để `RESUME` trong `NavCommandNode.check_escort_resume_gating()`:**
  1. Không có `unresolved_goals` hay `_unconfirmed_terminal`; `state == MissionState.PAUSED`, `_active_goal_handle is None`.
  2. Heartbeat `/tracking/session_state` tươi cả monotonic lẫn ROS clock ($\le 1.0\,\text{s}$), khớp `session_id`, `locked=True`, `state ∈ {PAUSED, LOCKED_WAIT_DESTINATION}`.
  3. `camera_ready != False`, `obs_fresh=True`, `auto_stop_active != True`, `position_valid=True`, `near_edge != True`, `depth_proven=True`, $0 < d \le 2.2\,\text{m}$.
  4. `/tracking/guard_status` tươi (nếu có), `resume_ready != False`, không có mã chặn an toàn (`ESCORT_STOP_*`, `CAMERA_*`, `OBSERVATION_*`, `DEGRADED_*`, ...).
  5. `/tracking/watchdog_status` tươi (nếu có), `tripped != True` và `active_zeroing != True`.
  6. Nếu bị từ chối: giữ nguyên `PAUSED`, phát phản hồi `REJECTED / ESCORT_RESUME_<REASON>`, **không xếp hàng để tự chạy lại sau**.
- **File mã nguồn đã sửa:**
  - `src/person_tracking/person_tracking/passenger_lock_manager.py` (`TrackingState.PAUSED`, `user_paused`, `auto_stop_active`, `near_edge`, `camera_ready`, xử lý `ESCORT_PAUSED` non-terminal và resume từ `PAUSED`).
  - `src/person_tracking/person_tracking/tracking_manager_node.py` (chấp nhận `NAVIGATING` từ `PAUSED`).
  - `src/person_tracking/person_tracking/velocity_guard.py` & `velocity_guard_node.py` (chặn manual teleop ở `PAUSED`, xóa `latest_cmd_vel` khi đóng gate, thêm `evaluate_resume_readiness()` và xuất `resume_ready`/`resume_block_reason` lên `/tracking/guard_status`).
  - `src/person_tracking/person_tracking/velocity_watchdog_node.py` (bổ sung topic chẩn đoán `/tracking/watchdog_status`).
  - `src/airport_robot_voice/airport_robot_voice/nav_command_node.py` (bật `pause`/`resume` trong `enable_escort=True`, thêm vào `supported_actions`, phát `ESCORT_PAUSED` non-terminal thay vì `GOAL_COMPLETED/CANCELED` khi pause, thêm `check_escort_resume_gating()`, giữ `PAUSED` khi `replace`, xóa sạch khi `cancel`, bảo toàn non-escort).
  - `src/.agent/UI_THIN_CLIENT_CONTRACT.md` (cập nhật mục hỗ trợ `pause`/`resume` trong `enable_escort: true`).
- **Kiểm thử:**
  - Thêm mới `src/airport_robot_voice/test/test_escort_pause_resume.py` gồm **16/16 ca** (`test_01`..`test_15` bắt buộc với dữ liệu thật qua `PassengerLockManager` / `VelocityGuard` / `VelocityWatchdog` không override giả, cộng `test_16_real_ros2_multinode_pause_resume_pipeline` chạy 4 node ROS 2 thật `TrackingManagerNode`, `VelocityGuardNode`, `VelocityWatchdogNode`, `NavCommandNode` qua topic ROS 2 thật).
  - Cập nhật `src/airport_robot_voice/test/test_ui_contract.py` (trước đây khẳng định `PAUSE_UNSUPPORTED_IN_ESCORT` theo đặc tả cũ; nay xác minh `pause` chuyển sang `PAUSED`, `supported_actions` có `pause`/`resume`, và `resume` không có phiên hợp lệ bị từ chối bằng `ESCORT_RESUME_*`).

### 16.4. Giai đoạn 4 — Thống nhất Workspace ROS 2 (`CONFIRMED`)

- Clean build trong shell sạch của container ROS 2 Jazzy (`source /opt/ros/jazzy/setup.bash` — không source `install_tracking`):
  - `colcon build --packages-select person_tracking airport_robot_voice --symlink-install`: **`PASS`** (`1.32s`).
- Xác minh trên overlay thống nhất duy nhất (`/home/ws/install/setup.bash`):
  - `ros2 pkg prefix person_tracking` $\rightarrow$ `/home/ws/install/person_tracking`
  - `ros2 pkg prefix airport_robot_voice` $\rightarrow$ `/home/ws/install/airport_robot_voice`
  - Các package khác (`linorobot2_navigation`, `astra_camera`, `sllidar_ros2`, `teleop_pkg`) đều trỏ về `/home/ws/install/<pkg>`, không bị ảnh hưởng.
  - Toàn bộ 6 executable của `person_tracking`, 5 executable của `airport_robot_voice`, các launch file và config JSON/YAML phân giải đầy đủ từ `/home/ws/install/`.
- Đã cập nhật 4 script `src/person_tracking/test/execute_*.sh`, `.gitignore`, `COMMANDS_TRACKING.md`, `COMMANDS_VOICE.md`, `PHASE11_PREPARATION_GUIDE.md` và các file `.agents/` (`02-environment-ros2.md`, `02-environment-and-hardware.md`, `04-known-issues-decisions-and-status.md`, `ros2-jazzy/SKILL.md`, `project-audit/SKILL.md`, `regression-testing/SKILL.md`), sau đó **đã xóa hoàn toàn** `build_tracking/`, `install_tracking/`, `log_tracking/`.

### 16.5. Giai đoạn 5 — Dọn dẹp Repository và Kiểm toán Thư mục Gốc (`CONFIRMED`)

- **Đã xóa khỏi working tree:** `src/airport_robot_voice/experiments/fuzzy_matching_eval/` (7 file); toàn bộ dữ liệu và báo cáo thí nghiệm `SequenceMatcher` vẫn được bảo toàn vĩnh viễn trong lịch sử Git tại commit **`19477de2d6fce70ba0415f742066b990c23a95aa`**.
- **Giữ gọn:** `src/airport_robot_voice/experiments/nlu_scoring_eval/` (thí nghiệm Giai đoạn 2).
- **Kiểm toán file tại thư mục gốc `/home/ws/`:**
  - `yolo26n-pose.pt` (`7.87 MB`, tracked): **GIỮ NGUYÊN** — được tham chiếu trực tiếp làm `model_path` mặc định tại 8 file mã nguồn/launch/test của `person_tracking` (`person_detector_node.py:47`, `multi_person_tracker.py:112`, `perception_pipeline.launch.py:23`, `astra_tracking_debug.launch.py:22`, `webcam_debug.launch.py:20`, ...).
  - `kiem_tra_bringup.py` (`10.7 KB`, tracked): **GIỮ NGUYÊN** — script chẩn đoán bringup phần cứng cá nhân của người dùng.
  - `voice-test.wav` (`119 KB`, tracked): **GIỮ NGUYÊN** — tệp WAV mẫu thử STT thủ công.
- **Bảo toàn bắt buộc:** `src/airport_robot_voice/resource/airport_robot_voice`, `src/person_tracking/resource/person_tracking`, `src/person_tracking/fixtures/synthetic_video.mp4` và repository độc lập `src/sllidar_ros2/` (không sửa, không xóa, không stage).

### 16.6. Giai đoạn 6 — Dữ liệu Chuẩn Báo cáo Đồ án II (Bản đồ Thật `22_10_c7`) & Phân loại Bằng chứng

- **Bản đồ thật `22_10_c7` (`places.json`, 6 điểm đích):** `gate_b1`, `gate_b2`, `gate_b3`, `restroom`, `waiting_lounge`, `info_desk`.
- **Phân tích định lượng câu `"Dẫn tôi đến cổng B1"` trên `places.json`:**
  - Chuẩn hóa: `"dân tôi đên công b1"` $\rightarrow$ từ nội dung: `['dân', 'công', 'b1']`.
  - DF / IDF ($N=23$): `'dân'` ($df=5, \text{IDF}=2.3863$), `'công'` ($df=2, \text{IDF}=3.0794$), `'b1'` ($df=1, \text{IDF}=3.4849$); tổng mẫu số $W_{\text{total}} = 8.9506$.
  - Điểm 23 ý định: `guide_me` đạt $S_{\text{base}} = 100.00$ (khớp boost `"dân tôi đên"`, $L=3$: `115.00` theo `B(90,5)`, `145.00` theo `C(0,15)`); `ask_gate_location` (`34.40`); `capability`/`ask_checkin`/`cancel_robot`/`ask_status` (`26.66`); 17 ý định còn lại (`0.00`). Trích xuất đích: `target='gate_b1'`, `action='navigate'`.
- **Phân loại bằng chứng nghiêm ngặt:**
  - **Văn bản offline:** Tập `364` câu `dataset_voice_23intents.json`, tập `80` câu `dataset_real_22_10_c7.json`, `4` transcript Faster-Whisper đã lưu.
  - **Kiểm thử ROS 2 trong container (`ROS_DOMAIN_ID=42`, `/home/ws/install`):** `359` ca kiểm thử unit/integration/stress của `airport_robot_voice` và `person_tracking`.
  - **Mô phỏng Gazebo:** Đã kiểm chứng ở các đợt nghiệm thu trước (chưa chạy lại lượt Gazebo mới trong phiên này — `NOT RUN` cho phiên hiện tại).
  - **Phần cứng robot thật (Astra S + LiDAR + ESP32-S3 + Micro ThinkPad + loa thật):** **`CHƯA THU THẬP` / `NOT RUN`** trong phiên này (bao gồm: tỷ lệ WER/tốc độ STT thực địa trong tiếng ồn sân bay, thời gian phản hồi pause/resume end-to-end trên bánh xe thật, sai số khoảng cách Astra S thực tế theo cự ly và độ ổn định bám hành khách nhiều người thực địa).

### 16.7. Giai đoạn 7 — Tổng hợp Kết quả Kiểm thử Toàn diện (`ROS_DOMAIN_ID=42`, Overlay Thống nhất `/home/ws/install`)

| Nhóm kiểm thử | Trước (`19477de`) | Sau (overlay `/home/ws/install`) | Trạng thái |
|---|---:|---:|---|
| `airport_robot_voice` (`pytest -q src/airport_robot_voice/test`) | `152 PASS` | **`168 PASS`, `0 FAIL`, `0 SKIP`** (`+16` ca Escort pause/resume, gồm đa-node ROS 2 thật) | **PASS** |
| `person_tracking` non-stress (`pytest -q src/person_tracking/test --ignore=...stress.py`) | `185 PASS` | **`185 PASS`, `0 FAIL`, `0 SKIP`** | **PASS** |
| `person_tracking` runtime stress (`test_t25_ros_runtime_stress.py`) | `6 PASS` | **`6 PASS`, `0 FAIL`, `0 SKIP`** | **PASS** |
| **Tổng cộng 2 package (`airport_robot_voice` + `person_tracking`)** | **`343 PASS`** | **`359 PASS`, `0 FAIL`, `0 SKIP`** | **PASS** |
| Các package khác trong workspace (`linorobot2`, `astra_camera`, `sllidar_ros2`, `teleop_pkg`) | — | Chưa chạy test riêng (đã xác minh prefix overlay) | **NOT RUN** |
| Kiểm thử phần cứng trên robot thật | — | Không phát lệnh chuyển động tới xe thật | **NOT RUN** |


---

## 17. Chốt Cấu hình NLU `C(20, 80)` Không `priority`, Hoàn thiện An toàn Pause Tức thời & Fail-Closed Resume Escort (2026-12-22)

- **Commit nền:** `6ad5c9ee0ca419c76758c08c6998ba36bd4efc6a`
- **Workspace & Overlay thống nhất:** `/home/ws/build`, `/home/ws/install`, `/home/ws/log` (xác minh `0` thư mục `*_tracking`, build `1.32s`).

### 17.1. Áp dụng chính thức NLU `C(20, 80)` không `priority` và đánh giá trên tập độc lập mới (`CONFIRMED`)
- Áp dụng trực tiếp vào `src/airport_robot_voice/airport_robot_voice/nlu.py` và `src/airport_robot_voice/config/intents.json`:
  - Công thức $S_{\text{new}} = S_{\text{base}} + 20L$, ngưỡng `threshold = 80.0`, loại bỏ hoàn toàn `priority` và `priority_margin`, giữ `boost_keywords`, quy tắc phá hòa tất định theo thứ tự khai báo trong `intents.json` khi điểm bằng nhau tuyệt đối ($\le 10^{-9}$).
  - Sửa nguyên nhân gốc 10 câu kiểm tra: sửa lỗi `STOPWORDS` (bỏ `'lam'`, `'ơn'`, `'chưa'`; thêm `'chúng'`, `'ta'`, `'robot'`), chuẩn hóa slot mã cổng số dương về `_gate_` (`delexicalize_gate_codes()`), bổ sung cụm đối xứng đã có trong mẫu/alias (`đưa tôi tới`, `bàn thông tin`, `đang đi đâu đấy/vậy/thế`), giữ nhánh đổi đích thiếu dấu khi trích xuất rõ đúng 1 đích.
  - **Đính chính kiểm tra tồn tại `checkin`:** `places.json` (`22_10_c7`) gồm 6 địa điểm thực tế (`info_desk`, `checkin`, `gate_b1`, `gate_b2`, `gate_b3`, `toilet_1`) và `nlu.py:660-661, 681` luôn kiểm tra tồn tại `intent['place'] in self.places`.
  - **Nhãn `V040` (`"Nộp hành lý ký gửi ở chỗ nào?"`):** Trong `places_sim.json`, alias quá rộng `"hành lý"` của `baggage` (khu nhận hành lý) xung đột với nghiệp vụ *nộp hành lý ký gửi* tại `checkin` (`ask_checkin` đạt `100.0` nhưng bị `extract_all_targets()` gắn `baggage`) — ghi nhận rõ trong phân tích lỗi mà không sửa máy móc tập test.
  - **Đánh giá 1 lần trên tập độc lập mới `dataset_independent_v2.json` (`120` câu văn bản tự xây dựng trên `places.json`, `0` câu trùng sau chuẩn hóa với `dev/test/real_80`, không dò tham số):** `Exact = 94.17%`, `Valid Exact = 92.71%`, `OOS Rej = 100.00%`, `FAR_OOS = 0.00%`, `wm = 0`, `wi = 0` (`7/96` câu hợp lệ có từ bổ ngữ mới bị từ chối an toàn về `unknown`). Lưu ý: `real_80` (`dataset_real_22_10_c7.json`) là tập kiểm tra chức năng văn bản có `19` câu trùng sau chuẩn hóa với `dev/test` (không phải tập độc lập hay dữ liệu giọng nói thật); `FAR_OOS = 0.00%` không đồng nghĩa nhận dạng đúng `100%` hay an toàn tuyệt đối.

### 17.2. Hoàn thiện an toàn Pause tức thời và Fail-Closed Resume trong Escort (`CONFIRMED`)
- **Pause chặn vận tốc tức thời (`PAUSING` $\rightarrow$ `PAUSED`):**
  - Ngay khi `NavCommandNode.handle_pause_request()` tiếp nhận lệnh `pause` ở `NAVIGATING` hoặc `STARTING`, lập tức đặt `_escort_user_paused = True` và phát non-terminal `ESCORT_PAUSING` trên `/voice/nav_status` (không chờ Nav2 phản hồi hủy goal).
  - `PassengerLockManager` chuyển ngay sang `TrackingState.PAUSING` (`user_paused=True`, ghi nhận `paused_goal_attempt_ids`) $\rightarrow$ `VelocityGuard` lập tức đóng motion gate và ép `(0.0, 0.0, 0.0)` ở 20 Hz qua `VelocityWatchdog`.
  - Khi Nav2 từ chối hủy goal (`_on_pause_cancel_response`), `cancel_timeout` (`_on_cancel_timeout`) hoặc `terminal_timeout` (`_on_cancel_terminal_timeout`): chế độ Escort giữ fail-closed `PAUSING` + `_unconfirmed_terminal=True` + gate đóng `(0.0, 0.0, 0.0)`, không quay về `NAVIGATING` và không công bố `PAUSED` hoàn tất khi goal cũ chưa kết thúc.
  - Bản tin `/voice/nav_state` trễ hoặc `NAVIGATION_STARTED` cũ của `goal_attempt_id` đã pause bị từ chối (`STALE_PAUSED_GOAL_ATTEMPT_REJECTED`), không thể xóa `user_paused`.
- **Resume fail-closed & thống nhất ngưỡng khoảng cách:**
  - `check_escort_resume_gating()` bắt buộc phải nhận bản tin tươi, đầy đủ trường và đúng kiểu dữ liệu từ cả `/tracking/guard_status` (`resume_ready is True`, `resume_dist_m`) lẫn `/tracking/watchdog_status` (`tripped is False`, `active_zeroing is False`); thiếu, quá hạn, thiếu trường hoặc sai kiểu đều từ chối.
  - Gỡ bỏ tham số độc lập `escort_resume_max_distance_m` ở `NavCommandNode`, thống nhất một nguồn sự thật duy nhất từ `VelocityGuard` (`limits.resume_dist = 2.2 m`, công bố qua `resume_dist_m`).
  - Re-check điều kiện ngay trước khi gửi goal và lần nữa khi Nav2 chấp nhận goal (`on_goal_response`); chỉ thông báo `RESUMED / OK` sau khi Nav2 chấp nhận và mọi điều kiện an toàn vẫn thỏa mãn; hỗ trợ đầy đủ pause/resume khi đang `RESOLVING` (tìm đường `ComputePathToPose`).

### 17.3. Kết quả build và kiểm thử cuối cùng (`ROS_DOMAIN_ID=42`, `/home/ws/install` thống nhất)

| Hạng mục | Kết quả |
|---|---|
| Build hợp nhất (`colcon build --packages-select person_tracking airport_robot_voice --symlink-install`) | **PASS** (`1.32s`, `0` thư mục `*_tracking`) |
| `airport_robot_voice` (`pytest -q src/airport_robot_voice/test`) | **`176 PASS, 0 FAIL, 0 SKIP`** (gồm `47` test NLU/`22_10_c7` và `23` test Escort pause/resume với 2 pipeline 4-node ROS 2 thật + `ComputePathToPose`) |
| `person_tracking` non-stress (`pytest -q src/person_tracking/test --ignore=...stress.py`) | **`185 PASS, 0 FAIL, 0 SKIP`** |
| `person_tracking` runtime stress (`test_t25_ros_runtime_stress.py`) | **`6 PASS, 0 FAIL, 0 SKIP`** |
| **Tổng cộng 2 package (`airport_robot_voice` + `person_tracking`)** | **`367 PASS, 0 FAIL, 0 SKIP`** |
| Mô phỏng Gazebo mới trong lượt này | **NOT RUN** (giữ nguyên bằng chứng các lượt Gazebo trước) |
| Kiểm thử phần cứng robot thật (Astra S, LiDAR, ESP32-S3, micro/loa thật) | **NOT RUN** (`CHƯA THU THẬP`: WER thực địa, độ trễ pause/resume trên xe chạy thật, sai số depth Astra S theo cự ly thực tế) |

---

## 18. Gộp trạng thái `PAUSING`/`PAUSED` (cờ `pause_confirmed`) và đưa `src/sllidar_ros2` vào repo `ws` (`CONFIRMED`, nền `8dcfc80d`)

### 18.1. Gộp `PAUSING` và `PAUSED` thành một trạng thái `PAUSED` kèm `pause_confirmed`
- **Loại bỏ hoàn toàn `TrackingState.PAUSING` và `MissionState.PAUSING`:**
  - Tạm dừng chủ động chỉ dùng một trạng thái `PAUSED` ở cả `NavCommandNode` và `PassengerLockManager`, phân biệt bằng cờ `pause_confirmed` (`bool`) công bố đồng bộ trên `/voice/nav_state`, `/voice/ui_status`, `/voice/nav_status` và `/tracking/session_state`:
    - `state == "PAUSED"` & `pause_confirmed == False` (`USER_PAUSED_PENDING_STOP`): đã chặn chuyển động tức thời (`VelocityGuard` đóng gate `(0, 0, 0)`), đang chờ mục tiêu Nav2 cũ xác nhận kết thúc terminal; mọi lệnh `resume` bị từ chối (`PAUSE_NOT_CONFIRMED` / `UNCONFIRMED_TERMINAL_PENDING`) và không tự lưu chạy sau.
    - `state == "PAUSED"` & `pause_confirmed == True` (`USER_PAUSED`): mục tiêu Nav2 cũ đã xác nhận kết thúc (hoặc tạm dừng khi chưa gửi goal); chỉ lúc này mới được xét điều kiện an toàn để `resume`.
  - Luồng đổi đích khi đang `NAVIGATING`/`STARTING` (không phải tạm dừng chủ động) chuyển sang dùng `MissionState.CANCELING` kèm `_pending_replace_target`/`_pending_replace_category` (không gán nhầm vào `PAUSED`). Đổi đích khi đang `PAUSED` (kể cả lúc `pause_confirmed == False`) cập nhật đích mới và giữ nguyên trạng thái `PAUSED`.
  - Khi hủy goal bị từ chối/lỗi/timeout trong Escort: giữ `PAUSED` với `pause_confirmed=False`, `_unconfirmed_terminal=True` và tiếp tục chặn vận tốc. Khi `SUCCEEDED`/`CANCELED`/`ABORTED` kết thúc phiên: xóa sạch `user_paused`, `pause_confirmed`, `paused_goal_attempt_ids`.

### 18.2. Đưa mã nguồn `src/sllidar_ros2` thành thư mục thường trong `ws`
- Nguồn gốc: `https://github.com/Slamtec/sllidar_ros2.git`, nhánh `main`, commit `34300099fadfc772965962dec837bf436706188f` (`bugfix:set the minimum distance to 5cm`), `0` thay đổi cục bộ trước khi chuyển đổi.
- Backup metadata `.git` ngoài workspace: `/home/thuytran/backups/sllidar_ros2_git_20261223/dot_git` (kèm `ORIGIN_METADATA.txt`).
- Đã xóa `src/sllidar_ros2/.git`, bổ sung mục `Upstream Provenance` vào `src/sllidar_ros2/README.md`, giữ nguyên `LICENSE` và toàn bộ `104/104` file nguồn (đối chiếu SHA-256 trước/sau trùng khớp 100%).

### 18.3. Siết fail-closed trước commit (pause in-flight và xác thực kiểu `pause_confirmed`)
- **Pause khi goal đã gửi nhưng chưa nhận goal response (`_active_goal_handle is None`):**
  - Bổ sung `_mark_pending_goals_for_cancel()` và `_has_inflight_or_unresolved_goals()` trong `NavCommandNode`: bất biến trong `_transition_to_paused()`, `handle_pause_request()` (`NAVIGATING` / `STARTING`), `send_nav_goal()` và `on_goal_response()` tuyệt đối không đặt `_pause_confirmed = True` khi còn `_pending_goal_future`, `has_unresolved_goals()`, `_active_goal_handle` hoặc `_unconfirmed_terminal`.
  - Xử lý đầy đủ `_on_acceptance_timeout()` khi đang `PAUSED` (`_pause_confirmed=False`): bật `_unconfirmed_terminal=True`, giữ `_current_goal_attempt_id` để nếu Nav2 chấp nhận muộn sau đó thì `on_goal_response()` gắn handle, khởi động `cancel_timer`, gửi hủy, `_on_delayed_cancel_confirmed()` khởi động `cancel_terminal_timer` (hoặc giữ fail-closed nếu cancel bị từ chối/lỗi), và chỉ đặt `_pause_confirmed=True` sau khi `_on_delayed_cancel_terminal_result()` nhận đúng `STATUS_CANCELED`.
- **Fail-closed khi `pause_confirmed` bị thiếu, `null` hoặc sai kiểu trong trạng thái `PAUSED`:**
  - `PassengerLockManager.on_voice_nav_status()` yêu cầu `isinstance(raw_pc, bool) and raw_pc is True` kèm `goal_attempt_id` khớp `bound_goal_attempt_id` mới xác nhận `pause_confirmed=True`. Thiếu trường (kể cả publisher cũ), `None` hay kiểu không phải `bool` (`"true"`, `"false"`, `1`, `0`, `[]`) vẫn đóng gate `PAUSED` tức thời nhưng giữ `pause_confirmed=False` và giữ nguyên binding `goal_attempt_id` (chặn resume).
  - `NavCommandNode` (`check_escort_resume_gating`, `_check_session_validity_for_acceptance`) và `VelocityGuard` (`evaluate_resume_readiness`) kiểm tra nghiêm ngặt `isinstance(raw_pc, bool)` và `raw_pc is True` khi `state == "PAUSED"`, trả rõ `PAUSE_CONFIRMED_MISSING` / `PAUSE_CONFIRMED_INVALID` / `PAUSE_NOT_CONFIRMED`.

### 18.4. Kết quả build và kiểm thử cuối cùng (`ROS_DOMAIN_ID=42`, `/home/ws/install`)
- Build hợp nhất `colcon build --packages-select person_tracking airport_robot_voice --symlink-install`: **PASS** (`1.26s`, `0` thư mục `*_tracking`; `sllidar_ros2` đã xác minh build PASS `1.41s` ở lượt ngay trước).
- `airport_robot_voice` (`pytest -q src/airport_robot_voice/test`): **`184 PASS, 0 FAIL, 0 SKIP`** (`145.99s`, gồm `test_24`..`test_28` trong `test_escort_pause_resume.py`).
- `person_tracking` non-stress: **`187 PASS, 0 FAIL, 0 SKIP`** (`26.03s`, thêm 2 unit test fail-closed `pause_confirmed` trong `test_tracking_manager.py` và `test_velocity_guard.py`).
- `person_tracking` runtime stress (`test_t25_ros_runtime_stress.py`): **`6 PASS, 0 FAIL, 0 SKIP`** (`33.79s`).
- **Tổng cộng 2 package:** **`377 PASS, 0 FAIL, 0 SKIP`**. Phần cứng robot thật và giao diện web: **`NOT TESTED`**.

---

## 19. Đồng bộ vị trí lắp đặt thực tế camera sau (`camera_x_offset = +0.20 m`, hướng về sau, `HFOV = 60°`) (`CONFIRMED`, nền `83462f35`)

### 19.1. Phạm vi đồng bộ mã nguồn, TF, launch và trực quan hóa
- **Mô hình dự báo FOV (`velocity_guard.py`, `velocity_guard_node.py`, `escort_navigation_real.launch.py`, `gazebo_escort_integration.launch.py`):**
  - Đổi `GuardLimits.camera_x_offset` từ `-0.20` sang `+0.20` m; giữ nguyên công thức `x_base = camera_x_offset - depth`, `z_pred = -(xb - camera_x_offset)` và `camera_hfov_deg = 60.0`.
  - Khai báo tường minh tham số ROS `camera_x_offset` (`0.20`) và `camera_hfov_deg` (`60.0`) trong `VelocityGuardNode` và truyền qua launch arguments ở `escort_navigation_real.launch.py` và `gazebo_escort_integration.launch.py`.
- **Cấu hình TF URDF (`linorobot2_description/urdf/mecanum_properties.urdf.xacro`):**
  - Cập nhật `depth_sensor_pose` từ `xyz="0.2375 0 0.06" rpy="0 0 0"` sang `xyz="0.20 0 0.06" rpy="0 0 ${pi}"` (áp dụng đồng bộ cho cả URDF robot thật lẫn URDF Gazebo). Ghép với `camera_link -> camera_color_optical_frame` chuẩn REP-103 của driver Astra (`rpy=(-pi/2, 0, -pi/2)`) tạo đúng phép biến đổi ADR-10: `X_base = +0.20 - Z_opt`, `Y_base = +X_opt`, `Z_base = z_cam - Y_opt`. (Cao độ `z = 0.06 m` giữ theo URDF hiện có; cần đo thực tế nếu sử dụng tọa độ trục Z.)
- **Phép chiếu hình học & mô phỏng/RViz (`rear_camera_geometry.py`, `sim_passenger_viz.py`, `fake_passenger_cli.py`, `corridor_turn_benchmark.py`):**
  - Đổi `create_synthetic_rear_mount()` default `translation` từ `(-0.20, 0.0, 0.25)` sang `(0.20, 0.0, 0.25)`; cập nhật `cam_x_offset = 0.20` và `CAM_X_OFFSET = 0.20` đồng bộ ở RViz marker (`rear_camera`, `camera_fov`), CLI khách giả lập và benchmark hành lang.

### 19.2. Tính lại ví dụ và đồ thị dự báo FOV (`-0.20 m` vs `+0.20 m`, `HFOV = 60°`)
- Vì `x_0 = camera_x_offset - d`, khi đổi từ `-0.20 m` sang `+0.20 m`, cánh tay đòn quay quanh tâm `base_link` (`|x_0| = d - 0.20`) giảm `0.40 m`, giúp độ lệch ngang dự báo `|e_pred(t)|` khi robot quay nhỏ hơn đáng kể:
  - **VD1** (`d=1.50 m, e_0=0.00, vx=0.30, wz=+0.40`): `max |e_pred|` trên `0.8 s` giảm từ **`0.612`** (`-0.20 m`) xuống **`0.474`** (`+0.20 m`, `-22.5%`).
  - **VD2** (`d=1.50 m, e_0=+0.35, vx=0.30, wz=+0.40`): `-0.20 m` cho thô `0.971 > 0.88` (Guard bóp `wz` còn `0.278 rad/s`); `+0.20 m` cho `0.819 <= 0.88` (giữ nguyên `wz = 0.400 rad/s`).
  - **VD3** (Quay tại chỗ `d=1.20 m, e_0=+0.30, vx=0.00, wz=+0.40`): `-0.20 m` cho `1.039` (`ESCORT_PREDICTIVE_FOV_WAIT`, dừng hẳn); `+0.20 m` cho `0.818 <= 0.88` (`ESCORT_PREDICTIVE_PASS`, `wz = 0.400 rad/s`).
  - **VD4** (`d=1.40 m, e_0=+0.55, vx=0.35, wz=+0.35`): cả hai giảm `wz` về `0.175 rad/s`, `max |e_pred|` sau điều tiết giảm từ `0.744` xuống `0.682`.
  - **Ngưỡng `wz` chạm `0.88`** (`d=1.50 m, e_0=+0.20, vx=0.30`): mở rộng từ `0.440 rad/s` lên `0.560 rad/s` (`+27.3%`).
- Đồ thị đối chứng: `src/.agent/person_tracking/evidence/predictive_fov_camera_offset_comparison.png`.

### 19.3. Kết quả build và regression test (`ROS_DOMAIN_ID=42`, `/home/ws/install`)
- `colcon build --packages-select linorobot2_description person_tracking airport_robot_voice --symlink-install`: **PASS** (`1.29s`).
- `xacro` kiểm chứng `linorobot2_description/urdf/robots/mecanum.urdf.xacro` & `person_tracking/urdf/robots/mecanum.urdf.xacro`: **PASS** (`origin rpy="0 0 3.141592653589793" xyz="0.20 0 0.06"`).
- `person_tracking` non-stress: **`188 PASS, 0 FAIL, 0 SKIP`** (`26.11s`).
- `person_tracking` runtime stress: **`6 PASS, 0 FAIL, 0 SKIP`** (`33.82s`).
- `airport_robot_voice`: **`184 PASS, 0 FAIL, 0 SKIP`** (`145.41s`).
- **Tổng cộng:** **`378 PASS, 0 FAIL, 0 SKIP`**. Robot thật & Gazebo GUI chạy mới: **`NOT TESTED`**.
