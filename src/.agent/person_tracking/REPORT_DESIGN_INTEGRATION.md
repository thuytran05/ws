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
