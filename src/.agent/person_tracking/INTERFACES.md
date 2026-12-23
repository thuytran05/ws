# PERSON TRACKING — ĐẶC TẢ HỢP ĐỒNG GIAO DIỆN CHÍNH THỨC (INTERFACES SPECIFICATION)

**Phân hệ:** `person_tracking`  
**Phiên bản:** 1.0 — 23/11/2026 (Phase 1)  
**Trạng thái:** BẢN HỢP ĐỒNG ĐỀ XUẤT (Formal Proposal for Multi-Agent Integration)  
**Áp dụng:** Giao tiếp nội bộ Tracking, giao tiếp liên phân hệ với Voice (`airport_robot_voice`), và chuỗi vận tốc Nav2.

---

## 1. Nguyên tắc Phân quyền và Định danh (Correlation & Identity Principles)

Để đảm bảo hai agent hoạt động song song không bao giờ xung đột trạng thái hoặc bị kích hoạt bởi các bản tin cũ:

1. **Phân biệt rạch ròi 4 loại Định danh (Identifiers):**
   - `session_id` (UUIDv4, do `escort_tracking_manager` sinh): Định danh duy nhất cho một phiên phục vụ một hành khách cụ thể từ lúc giơ tay khóa thành công đến khi tới đích hoặc bị hủy.
   - `person_track_id` (Integer, do `passenger_perception` gán): ID nhận dạng quang học của thuật toán ByteTrack (ví dụ `3`). Tuyệt đối không dùng `target_id` chung chung để tránh nhầm với điểm đến!
   - `destination_id` / `destination_name` (String, do `airport_robot_voice` phân tích NLU): Định danh vị trí đích đến trong sân bay (ví dụ `"gate_1"`, `"restroom_2"`).
   - `mission_id` & `goal_attempt_id` (UUIDv4, do `airport_robot_voice` quản lý): Định danh phiên nhiệm vụ tổng thể và lần thử gửi goal cụ thể sang Nav2 Action Server.
   - `nav2_action_goal_id` (UUID 16 bytes của ROS 2 Action Goal): ID kỹ thuật do ActionClient của Nav2 sinh ra.
2. **Miền Thời gian (Clock Domain):**
   - Sử dụng chuẩn `builtin_interfaces/msg/Time` (sec + nanosec) lấy từ ROS Clock (`node->get_clock()->now()`).
   - Trong môi trường mô phỏng Gazebo (`use_sim_time = true`), toàn bộ các node đồng bộ theo topic `/clock`.
   - Các kiểm tra thời gian thực (watchdog timer, stream timeout) sử dụng thời gian đơn điệu `time.monotonic()` độc lập với việc dừng/nhảy của `/clock`.
3. **Phương thức Truyền tải (Transport Format):**
   - Để tương thích 100% với mã nguồn hiện hữu của `airport_robot_voice` (đang dùng `std_msgs/msg/String` bọc JSON serialize), các giao diện liên phân hệ bước đầu được triển khai qua **JSON String có schema chặt chẽ**.
   - Nếu bản tin bị lỗi cú pháp JSON hoặc thiếu trường bắt buộc, phía nhận phải ghi log cảnh báo và giữ nguyên trạng thái an toàn hiện tại, **tuyệt đối không crash node**.

---

## 2. Chi tiết Đặc tả Các Giao diện (Interface Specifications)

### 2.1. Giao diện Cấp phép: `/tracking/session_state`
- **Chủ quản (Producer/Owner):** `escort_tracking_manager`
- **Bên tiêu thụ (Consumer):** `airport_robot_voice/nav_command_node`
- **Kiểu ROS 2:** `std_msgs/msg/String` (JSON format)
- **QoS:** Depth=1, Durability=TRANSIENT_LOCAL, Reliability=RELIABLE
- **Tần số:** Phát khi có sự kiện chuyển trạng thái (Event-driven) và phát định kỳ nhịp tim 5 Hz (Heartbeat). Hạn sử dụng bản tin (`freshness_ttl`): 1.0 giây.
- **JSON Schema:**
  ```json
  {
    "$schema": "https://json-schema.org/draft/2020-12/schema",
    "title": "TrackingSessionState",
    "type": "object",
    "properties": {
      "schema_version": { "type": "string", "enum": ["1.0"] },
      "stamp": {
        "type": "object",
        "description": "Thời điểm phát nhịp tim (heartbeat) hiện tại theo ROS Clock",
        "properties": {
          "sec": { "type": "integer" },
          "nanosec": { "type": "integer" }
        },
        "required": ["sec", "nanosec"]
      },
      "last_observation_stamp": {
        "type": "object",
        "description": "Thời điểm chụp quang học thực tế của frame quan sát gần nhất được xử lý",
        "properties": {
          "sec": { "type": "integer" },
          "nanosec": { "type": "integer" }
        },
        "required": ["sec", "nanosec"]
      },
      "obs_fresh": {
        "type": "boolean",
        "description": "True nếu quan sát đến trong vòng 0.4s; False nếu mất frame hoặc quá hạn"
      },
      "sequence_num": { "type": "integer", "minimum": 0 },
      "session_id": { "type": "string", "format": "uuid" },
      "state": {
        "type": "string",
        "enum": ["IDLE", "LOCKED_WAIT_DESTINATION", "NAVIGATING", "PAUSED", "WAITING_FOR_PASSENGER", "ABORTING", "ARRIVED", "FAULT"],
        "description": "Chỉ dùng một trạng thái PAUSED cho tạm dừng chủ động (không dùng PAUSING); phân biệt đang chờ goal Nav2 cũ kết thúc hay đã sẵn sàng xét resume bằng cờ pause_confirmed."
      },
      "locked": { "type": "boolean" },
      "person_track_id": { "type": "integer" },
      "person_distance_m": { "type": "number", "minimum": 0.0 },
      "depth_proven": { "type": "boolean" },
      "confidence": { "type": "number", "minimum": 0.0, "maximum": 1.0 },
      "reason_code": { "type": "string" },
      "source_session_id": { "type": "string" },
      "mission_id": { "type": ["string", "null"] },
      "goal_attempt_id": { "type": ["string", "null"] },
      "nav2_uuid": { "type": ["string", "null"] },
      "user_paused": { "type": "boolean", "description": "True khi hành khách chủ động tạm dừng; hành khách quay lại không được tự xóa cờ này." },
      "pause_confirmed": { "type": "boolean", "description": "Chỉ True khi state=='PAUSED' và goal Nav2 cũ đã xác nhận kết thúc terminal. Khi False, xe đã chặn vận tốc về 0 nhưng chưa cho phép tiếp tục." }
    },
    "required": ["schema_version", "stamp", "sequence_num", "session_id", "state", "locked", "person_track_id", "confidence", "source_session_id"]
  }
  ```
- **Ví dụ Payload:**
  ```json
  {
    "schema_version": "1.0",
    "stamp": { "sec": 1732320000, "nanosec": 500000000 },
    "last_observation_stamp": { "sec": 1732320000, "nanosec": 420000000 },
    "obs_fresh": true,
    "sequence_num": 42,
    "session_id": "f47ac10b-58cc-4372-a567-0e02b2c3d479",
    "state": "LOCKED_WAIT_DESTINATION",
    "locked": true,
    "person_track_id": 3,
    "person_distance_m": 1.45,
    "depth_proven": false,
    "confidence": 0.94,
    "reason_code": "HAND_RAISE_HELD_NEAREST",
    "source_session_id": "src-live-cam-01",
    "mission_id": null,
    "goal_attempt_id": null,
    "nav2_uuid": null
  }
  ```
- **Quy tắc Kiểm tra tại Voice (Gating Rule):**
  - Khi người dùng nói lệnh điểm đến: Voice kiểm tra bản tin `/tracking/session_state` mới nhất (tuổi bản tin heartbeat $\le 1.0s$).
  - Chỉ khi `locked == true` VÀ `state == "LOCKED_WAIT_DESTINATION"` VÀ `obs_fresh == true`: Voice mới chấp nhận điểm đến và gửi Goal sang Nav2.
  - Nếu `obs_fresh == false` (hoặc `reason_code == "OBSERVATION_STALE"`): Voice từ chối khởi hành vì mục tiêu bị mất dấu trước khi xuất phát.
  - Nếu `locked == false`: Voice từ chối bằng giọng nói (ví dụ: *"Xin quý khách vui lòng giơ tay để tôi nhận diện trước khi chọn điểm đến"*).

---

### 2.2. Giao diện Yêu cầu An toàn: `/tracking/safety_request`
- **Chủ quản (Producer/Owner):** `escort_tracking_manager`
- **Bên tiêu thụ (Consumer):** `airport_robot_voice/nav_command_node`
- **Kiểu ROS 2:** `std_msgs/msg/String` (JSON format)
- **QoS:** Depth=10, Reliability=RELIABLE
- **Cơ chế & Vòng đời request_id:**
  * Sinh duy nhất một `request_id` (UUIDv4) khi bước vào chuỗi hủy `ABORTING`.
  * **Tái sử dụng nguyên vẹn** `request_id` này cho tối đa 3 lần gửi lại (retry) cách nhau 200 ms (tổng 4 lần phát) cho đến khi nhận được ACK.
  * Voice **bắt buộc phản hồi ACK** mang cùng `request_id`, `session_id`, và `goal_attempt_id` trên topic `/voice/nav_status`.
  * **Hạn chót Terminal (3.0s):** Khi nhận ACK đầu tiên, Tracking kích hoạt bộ đếm hạn chót xác nhận Terminal. Các bản tin ACK trùng (duplicate ACK) tiếp theo **tuyệt đối không được kéo dài** hạn chót này.
  * Quá hạn 3 lần retry không có ACK HOẶC quá 3.0s sau ACK không nhận được bản tin Terminal: Tracking chuyển sang `FAULT`, kích hoạt cờ `unconfirmed_terminal = true`, chốt dừng 0 và chặn khóa khách mới cho đến khi có xác nhận kết thúc.
- **JSON Schema:**
  ```json
  {
    "$schema": "https://json-schema.org/draft/2020-12/schema",
    "title": "TrackingSafetyRequest",
    "type": "object",
    "properties": {
      "schema_version": { "type": "string", "enum": ["1.0"] },
      "stamp": {
        "type": "object",
        "properties": {
          "sec": { "type": "integer" },
          "nanosec": { "type": "integer" }
        },
        "required": ["sec", "nanosec"]
      },
      "request_id": { "type": "string", "format": "uuid" },
      "session_id": { "type": "string", "format": "uuid" },
      "command": { "type": "string", "enum": ["STOP", "WAIT", "ABORT", "RESUME"] },
      "reason_code": {
        "type": "string",
        "enum": ["TARGET_LOST_PROLONGED", "OUT_OF_FOV", "AMBIGUOUS_ID", "CAMERA_FREEZE", "EMERGENCY_STOP", "RESUME_CONFIRMED"]
      },
      "message": { "type": "string" }
    },
    "required": ["schema_version", "stamp", "request_id", "session_id", "command", "reason_code"]
  }
  ```
- **Hành vi Xử lý:**
  - `command == "ABORT"`: Voice lập tức gọi `cancel_goal_async` trên ActionClient của Nav2, chuyển trạng thái Voice sang CANCELING, và phát TTS giải thích lý do mất khách.
  - `command == "WAIT"`: Voice tạm dừng tiến trình (nếu hỗ trợ pause) hoặc giữ trạng thái chờ.
  - **Ràng buộc an toàn:** Phân hệ Tracking **KHÔNG CHỜ PHẢN HỒI** từ Voice để dừng xe. Ngay khi phát lệnh `ABORT` hoặc `WAIT`, `escort_velocity_guard` đã lập tức ép vận tốc về 0.

---

### 2.3. Giao diện Phản hồi Trạng thái Nav2 từ Voice: `/voice/nav_status`
- **Chủ quản (Producer/Owner):** `airport_robot_voice/nav_command_node`
- **Bên tiêu thụ (Consumer):** `escort_tracking_manager`
- **Kiểu ROS 2:** `std_msgs/msg/String` (JSON format)
- **QoS:** Depth=1, Durability=TRANSIENT_LOCAL, Reliability=RELIABLE
- **Cấu trúc Payload đề xuất:**
  ```json
  {
    "schema_version": "1.0",
    "stamp": { "sec": 1732320060, "nanosec": 987654321 },
    "session_id": "f47ac10b-58cc-4372-a567-0e02b2c3d479",
    "mission_id": "a1b2c3d4-e5f6-7a8b-9c0d-1e2f3a4b5c6d",
    "goal_attempt_id": "11223344-5566-7788-99aa-bbccddeeff00",
    "nav2_uuid": "0a1b2c3d-4e5f-6a7b-8c9d-0e1f2a3b4c5d",
    "destination_id": "gate_1",
    "status": "SUCCEEDED",
    "nav_event": "GOAL_COMPLETED",
    "is_terminal": true,
    "message": "Đã dẫn hành khách đến Cổng 1 an toàn."
  }
  ```
- **Xử lý Sự kiện Đặc biệt (Corner Cases):**
  1. **Kết quả đến muộn (Late arrival of old goal):** Nếu bản tin mang `session_id` cũ hoặc `is_terminal == true` nhưng không khớp phiên hiện tại, Tracking **hoàn toàn bỏ qua**, tránh việc một kết quả thành công cũ làm mở khóa hoặc xóa phiên mới.
  2. **Goal chưa xác nhận kết thúc (Unconfirmed Terminal):** Khi Tracking gửi yêu cầu `ABORT`, nếu Voice chỉ mới gửi ACK chấp nhận yêu cầu hủy mà chưa có xác nhận terminal (`is_terminal == true`) từ Nav2 Action Server:
     - Khách mới không được phép khóa!
     - Robot tuyệt đối không được cấp quyền di chuyển lại cho đến khi Nav2 hoàn toàn xác nhận Goal cũ đã hủy xong.
  3. **Tạm dừng chủ động (`status == "PAUSED"`, `nav_event == "ESCORT_PAUSED"`, `is_terminal == false`):**
     - Ngay khi nhận lệnh `pause` (kể cả khi goal đang `STARTING` / in-flight chưa có `goal_handle`), Voice chuyển sang `PAUSED` và phát `ESCORT_PAUSED` với `"pause_confirmed": false` để Tracking chuyển ngay `TrackingState.PAUSED` (`user_paused=true`, `pause_confirmed=false`, `reason_code="USER_PAUSED_PENDING_STOP"`) và `VelocityGuard` lập tức chặn vận tốc về `(0, 0, 0)`. Khi này **chưa được phép tiếp tục** (kể cả khi `_active_goal_handle is None` nhưng còn goal đang chờ phản hồi, hoặc khi Nav2 đã chấp nhận hủy nhưng chưa trả kết quả terminal).
     - Chỉ khi nhận kết quả terminal `CANCELED` (hoặc `goal_handle.accepted == False`) của đúng mục tiêu Nav2 cũ và không còn attempt unresolved nào khác (hoặc tạm dừng khi chưa gửi goal), Voice mới đặt `pause_confirmed=true` và phát `ESCORT_PAUSED` với `"pause_confirmed": true` (`reason_code="USER_PAUSED"`). Từ mốc này mới được xét điều kiện an toàn để `resume`.
     - **Fail-closed với trường `pause_confirmed` thiếu / `null` / sai kiểu:** Mọi consumer (`PassengerLockManager`, `NavCommandNode`, `VelocityGuard`) chỉ chấp nhận xác nhận khi `pause_confirmed` tồn tại và có đúng kiểu `boolean` với giá trị `true`. Trường hợp thiếu trường (kể cả publisher cũ), `null` hoặc sai kiểu (`"true"`, `"false"`, `1`, `0`, ...) **tuyệt đối không được coi là đã xác nhận** (`pause_confirmed=False`): `PassengerLockManager` vẫn kích hoạt chặn vận tốc `PAUSED` (`USER_PAUSED_MISSING_CONFIRMATION` / `USER_PAUSED_INVALID_CONFIRMATION`) và giữ nguyên binding `goal_attempt_id`, chặn resume (`PAUSE_NOT_CONFIRMED`) cho đến khi nhận bản tin hợp lệ có `pause_confirmed: true` khớp đúng `goal_attempt_id` hoặc bản tin terminal `is_terminal: true`.

---

### 2.4. Giao diện Nội bộ: `/tracking/observation`
- **Chủ quản (Producer):** `person_detector` (`PersonDetectorNode`)
- **Bên tiêu thụ (Consumer):** `escort_tracking_manager` (Phase 4 & 6)
- **Kiểu ROS 2:** `std_msgs/msg/String` (JSON format với schema chuẩn)
- **QoS:** Depth=10, Reliability=RELIABLE
- **Tần số:** 15 Hz (đồng bộ theo camera đầu vào)
- **JSON Schema Chính Thức (Schema Version 1.0):**
  ```json
  {
    "$schema": "https://json-schema.org/draft/2020-12/schema",
    "title": "TrackingObservation",
    "type": "object",
    "properties": {
      "schema_version": { "type": "string", "enum": ["1.0"] },
      "stamp": {
        "type": "object",
        "properties": {
          "sec": { "type": "integer" },
          "nanosec": { "type": "integer" }
        },
        "required": ["sec", "nanosec"]
      },
      "frame_id": { "type": "string" },
      "receive_monotonic_time": { "type": "number" },
      "source_mode": { "type": "string", "enum": ["live_astra", "video_replay", "bag_replay", "synthetic_fixture"] },
      "source_session_id": { "type": "string" },
      "data_quality": {
        "type": "string",
        "enum": ["VALID_RGBD", "RGB_ONLY", "UNVERIFIED_ALIGNMENT", "DEGRADED_NO_INFO", "STALE", "DIMENSION_MISMATCH", "FRAME_ID_MISMATCH", "INVALID_DEPTH"]
      },
      "processing_time_ms": { "type": "number", "minimum": 0.0 },
      "device": { "type": "string" },
      "active_track_ids": { "type": "array", "items": { "type": "integer" } },
      "lost_track_ids": { "type": "array", "items": { "type": "integer" } },
      "candidates": {
        "type": "array",
        "items": {
          "type": "object",
          "properties": {
            "track_id": { "type": ["integer", "null"] },
            "is_confirmed": { "type": "boolean" },
            "is_ambiguous": { "type": "boolean" },
            "confidence": { "type": "number", "minimum": 0.0, "maximum": 1.0 },
            "bbox_xyxy": { "type": "array", "items": { "type": "number" }, "minItems": 4, "maxItems": 4 },
            "torso_depth_m": { "type": ["number", "null"], "minimum": 0.0 },
            "depth_valid": { "type": "boolean" },
            "center_offset_x_norm": { "type": "number", "minimum": -1.0, "maximum": 1.0 },
            "near_edge": { "type": "boolean" },
            "keypoints": { "type": "array", "items": { "type": "array", "minItems": 3, "maxItems": 3 } },
            "bearing_optical_rad": { "type": ["number", "null"], "description": "Góc lệch phương vị quang học theta_opt = atan2(u - cx, fx)" },
            "bearing_base_rad": { "type": ["number", "null"], "description": "Góc lệch phương vị hệ robot base_link [-pi, pi]" },
            "position_base": { "type": ["array", "null"], "items": { "type": "number" }, "minItems": 3, "maxItems": 3, "description": "[X, Y, Z] trong base_link (meters)" },
            "geometry_valid": { "type": "boolean", "description": "True chỉ khi cả TF transform và depth đo lường đều hợp lệ" },
            "geometry_source": { "type": "string", "enum": ["TF_TRANSFORM", "SYNTHETIC_TEST", "OPTICAL_ONLY"] },
            "geometry_error": { "type": "string", "description": "Mã nguyên nhân khi không tính được tọa độ base (MISSING_TF, FRAME_ID_MISMATCH, v.v.)" }
          },
          "required": ["is_confirmed", "is_ambiguous", "confidence", "bbox_xyxy", "depth_valid", "center_offset_x_norm", "near_edge"]
        }
      }
    },
    "required": ["schema_version", "stamp", "frame_id", "receive_monotonic_time", "source_mode", "data_quality", "active_track_ids", "lost_track_ids", "candidates"]
  }
  ```
- **Ý nghĩa & Ràng buộc Kỹ thuật của Các Trường:**
  1. `stamp`: Thời điểm camera chụp ảnh quang học (lấy từ Header của ảnh RGB).
  2. `receive_monotonic_time`: Thời điểm node nhận ảnh đo bằng clock monotonic máy chủ; hoàn toàn miễn nhiễm với hiện tượng pause/nhảy của `/clock`.
  3. `source_session_id`: UUID của phiên nguồn hiện tại; khi đổi nguồn hoặc video loop sang vòng lặp mới, phiên được cấp mới để cô lập triệt để dữ liệu cũ.
  4. `track_id` & `is_confirmed`: ID do ByteTrack duy trì liên tục qua các frame. Chỉ có giá trị trong cùng một `source_session_id`. `track_id = null` hoặc `is_confirmed = false` biểu thị người mới xuất hiện chưa đủ độ tin cậy.
  5. `lost_track_ids`: Danh sách các track ID từng xuất hiện trong frame trước nhưng biến mất ở frame hiện tại; là tín hiệu cơ sở để kích hoạt bộ đếm grace period (0.25s) và visibility timeout (0.4s/1.2s) của FSM.
  6. `is_ambiguous`: Đánh dấu `true` khi có từ 2 bounding box giao nhau với $IoU > 0.35$ (cắt ngang, che khuất một phần). Khi cờ này bật, FSM bị cấm khóa khách mới.
  7. `depth_valid`: **Quy tắc an toàn tối cao về đo khoảng cách**:
     - Chỉ được mang giá trị `true` khi `data_quality == VALID_RGBD` VÀ các pixel depth vùng thân hội tụ trong dải an toàn $[0.4m, 5.0m]$ với độ phân tán $MAD \le 0.25m$.
     - Khi `data_quality == UNVERIFIED_ALIGNMENT` (camera Astra thật chưa kiểm chứng căn chỉnh), trường `depth_valid` **BẮT BUỘC PHẢI LÀ `false`**. Trường `torso_depth_m` có thể mang giá trị thô để chẩn đoán nhưng thuật toán chọn người gần nhất ở Phase 4 tuyệt đối không được sử dụng.
  8. **Phân định phạm vi:** Các logic ngữ nghĩa cử chỉ (`hand_raised`, `raise_duration_sec`), thuật toán chọn người gần nhất (`nearest_candidate_selection`), và quản lý phiên phục vụ (`session_id`) được bàn giao cho **Phase 4** và **Phase 6** thực thi.

---

### 2.5. Giao diện Chuỗi Vận tốc: `cmd_vel_smoothed` -> `cmd_vel_guarded` -> `cmd_vel`
- **Kiểu bản tin:** `geometry_msgs/msg/Twist`
- **Luồng dữ liệu:**
  1. `/tracking/cmd_vel_smoothed`: Do Nav2 `velocity_smoother` xuất ở 20 Hz.
  2. `/tracking/cmd_vel_guarded`: Do `escort_velocity_guard` xuất ở 20 Hz sang Collision Monitor.
  3. `/cmd_vel`: Do `collision_monitor` xuất ở 20 Hz tới Base Motor Controller / Gazebo Bridge.
- **Ràng buộc an toàn tuyệt đối:**
  1. **Strictly Zero /cmd_vel publishers:** Toàn bộ phân hệ `person_tracking` KHÔNG bao giờ tạo publisher trực tiếp lên topic `/cmd_vel`. Quyền phát lệnh cuối thuộc về Collision Monitor.
  2. **Active Continuous Zeroing:** `escort_velocity_guard` mặc định xuất Twist toàn 0 ở tần số 20 Hz. Bất kỳ vi phạm an toàn, mất khách, lỗi heartbeat, hoặc trạng thái không phải `NAVIGATING` đều lập tức ép vận tốc về 0.
  3. **Quy tắc Gating Chuyển động (Motion Gate):**
     - FSM ở trạng thái `NAVIGATING` và `locked == true`.
     - Nhịp tim `session_state` còn mới ($\le 1.0$s).
     - Khách còn nhìn thấy ($\le 0.40$s) và `obs_fresh == true`.
     - Chỉ dùng số đo depth đã xác nhận (`depth_valid == true` và `depth_proven == true`). Khi `UNVERIFIED_ALIGNMENT`, chế độ degraded ép vận tốc về 0.
     - Lệnh `cmd_vel_smoothed` còn mới ($\le 0.20$s) và được nhận **sau** thời điểm cổng di chuyển mở.
  4. **Điều khiển Cự ly & Hysteresis:**
     - Dải an toàn $[1.2m, 2.0m]$: Duy trì vận tốc Nav2 ($v_x = v_{x, \text{in}}$).
     - Dải dãn cách $(2.0m, 2.5m]$: Giảm dần trần tốc độ tuyến tính $\text{scale} = 1.0 - (d - 2.0) / 0.5$.
     - Vượt quá $2.5m$: Dừng hẳn ($v_x = 0$), chốt cờ dừng cự ly (`distance_stop_latched = true`).
     - Hysteresis: Trong khi chốt dừng, chỉ cho phép chạy lại khi cự ly rút ngắn về $\le 2.2m$.
     - Dưới $1.2m$: An toàn cự ly gần, giữ vận tốc Nav2, không tăng tốc và tuyệt đối không lùi xe vào người ($v_x \ge 0$).
     - Giữ `linear.y = 0.0` tuyệt đối.
  5. **Hiệu chỉnh Góc quay (Angular Trimming):**
     - Quy ước dấu camera sau ADR-10 (Camera nhìn về phía sau robot):
       * Khách lệch PHẢI ảnh ($e_x > 0$, tức phía sau bên phải robot): $\implies$ quay theo chiều kim đồng hồ (CW, $\Delta \omega < 0$).
       * Khách lệch TRÁI ảnh ($e_x < 0$, tức phía sau bên trái robot): $\implies$ quay ngược chiều kim đồng hồ (CCW, $\Delta \omega > 0$).
       * Khách ở GIỮA ảnh ($e_x = 0$): $\implies$ không hiệu chỉnh ($\Delta \omega = 0.0$).
     - Vùng chết (Deadband): $|e_x| \le 0.08 \implies \Delta \omega = 0.0$.
     - Bão hòa: $|\Delta \omega| \le 0.20$ rad/s.
     - Giảm tốc mép ảnh: $|e_x| > 0.70 \implies$ giảm 50% tốc độ tiến ($v_x = 0.5 v_x$).
     - Zero Nav2 Invariance: Lệnh Nav2 bằng 0 thì xuất 0 (tuyệt đối không tự quay khi Nav2 đứng yên).
     - Xung đột hướng quay: Nếu lệnh quay Nav2 đối nghịch với việc giữ khách trong ảnh ở mép, ưu tiên dừng chờ.

---

## 6. Giao Diện Chẩn Đoán & Trường Mở Rộng Quan Sát (Debug-Only & Backward-Compatible)

- **Topic `/tracking/debug_lock_state` (`std_msgs/msg/String`, JSON, `RELIABLE` depth=10):**
  * Chủ quản: `escort_tracking_manager`. Chỉ dùng cho `DebugVisualizer` trong `person_detector_node`; **không** thay đổi hợp đồng `/tracking/session_state` hay `/tracking/safety_request` với Voice.
  * Chứa `state`, `locked`, `locked_track_id`, `locked_source_session_id`, `gesture_hold_time_sec`, và `gesture_candidates` (`source_session_id`, `track_id`, `accumulated_hold_sec`).
- **Trường mở rộng tương thích ngược trong `/tracking/observation` (`candidates[i]`):**
  * `near_edge` (bool): Phản ánh nguy cơ lệch ngang ra khỏi mép trái/phải (`near_horizontal_edge`). Không bật chỉ vì bounding box rộng ở giữa ảnh hoặc chạm mép trên/dưới.
  * `near_horizontal_edge` (bool): Bí danh tường minh của `near_edge`.
  * `bbox_clipped` (bool): Chỉ báo chất lượng quan sát khi bbox chạm vùng biên 8% trên trục X hoặc Y.
