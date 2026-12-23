# Hợp đồng Giao diện ROS 2 cho Thin Web Client (`airport_robot_voice` + `person_tracking`)

Tài liệu này mô tả hợp đồng chính thức giữa backend ROS 2 (trong `ws`) và một **thin web client** (hoặc Web Gateway chuyển tiếp sang ROS 2). Toàn bộ quyết định về chuyến đi, điểm đến, khóa hành khách, điều hướng và an toàn thuộc về các node trong `ws`. Khi web client hoặc web gateway tắt/ngắt kết nối, robot vẫn tiếp tục hoặc tự hủy chuyến an toàn theo thiết kế.

---

## 1. Nguyên tắc kiến trúc & phân tách quyền sở hữu

| Thành phần | Quyền sở hữu | Ghi chú |
|---|---|---|
| **Nav2 `NavigateToPose` & `ComputePathToPose`** | `nav_command_node` (`airport_robot_voice`) | UI **không bao giờ** gọi action Nav2 trực tiếp. |
| **Danh mục điểm đến (`places_file`)** | `nav_command_node` & `intent_node` | Nguồn sự thật duy nhất từ `places_file` đang nạp; UI **chỉ đọc**, không tự tạo/sửa file catalog riêng. |
| **NLU tiếng Việt** | `intent_node` (`airport_robot_voice`) | Xử lý câu tiếng Việt qua `NluEngine` từ `/voice/text`. |
| **Khóa hành khách & phiên phục vụ** | `tracking_manager` (`person_tracking`) | Phát `/tracking/session_state`; **không** đưa web account/user ID vào ID hành khách. |
| **An toàn chuyển động** | `velocity_guard` → `velocity_watchdog` → `collision_monitor` | Chuỗi `/cmd_vel_smoothed` → `/tracking/cmd_vel_guarded` → `/tracking/cmd_vel_watchdog` → `/cmd_vel`. |

---

## 2. Phân biệt các định danh (Identifiers)

| Trường | Nguồn cấp | Ý nghĩa |
|---|---|---|
| `client_request_id` | Web Client / UI | Định danh duy nhất do UI tạo cho mỗi yêu cầu (vd: `"ui-req-1732710001-1"`). Dùng để đối soát phản hồi & chống gửi trùng (idempotency), kể cả khi yêu cầu bị từ chối trước khi tạo `mission_id`. |
| `request_id` | Nội bộ Voice / Safety | Khi đi qua `/voice/ui_request` (hoặc `/voice/text` có `client_request_id`), mặc định gán bằng `client_request_id`. Với lệnh hủy khẩn từ Tracking (`/tracking/safety_request`), `request_id` là mã abort riêng của `tracking_manager` (lưu thành `abort_request_id`, **không** ghi đè `client_request_id`). |
| `session_id` | `tracking_manager` | Định danh phiên khóa hành khách hiện tại (vd: `"sess-1732710000-1"`). |
| `mission_id` | `nav_command_node` | Định danh chuyến đi do Voice tạo khi bắt đầu nhiệm vụ (vd: `"mis_1732710005000_1"`). |
| `goal_attempt_id` | `nav_command_node` | Định danh mỗi lần gửi goal tới Nav2 (vd: `"goal_1732710006000_1"`). |
| `nav2_uuid` | Nav2 Action Server | UUID của goal trong Nav2 (chuỗi hex). |

---

## 3. Bảng tổng hợp Topic & QoS

Tất cả các topic đều dùng `std_msgs/msg/String` với payload JSON UTF-8.

| Topic | Chiều | QoS (Durability / Reliability / Depth) | Mục đích |
|---|---|---|---|
| `/voice/places_catalog` | Backend → UI | `TRANSIENT_LOCAL` / `RELIABLE` / `1` | Danh mục điểm đến & nhóm điểm **chỉ đọc** sinh trực tiếp từ `places_file` đang chạy. |
| `/voice/ui_status` | Backend → UI | `TRANSIENT_LOCAL` / `RELIABLE` / `1` | Trạng thái tổng hợp cho UI (trạng thái hiện tại, `active_mission`, `last_terminal_mission`, `recent_requests` tối đa 20 yêu cầu gần nhất, `supported_actions`). |
| `/voice/nav_state` | Backend → UI | `TRANSIENT_LOCAL` / `RELIABLE` / `1` | Heartbeat & trạng thái chi tiết của `nav_command_node` (gồm `client_request_id`, `last_terminal_mission`, `distance_remaining`, `eta_seconds`). |
| `/voice/nav_status` | Backend → UI | `TRANSIENT_LOCAL` / `RELIABLE` / `1` | Sự kiện vòng đời điều hướng (`NAVIGATION_STARTED`, `GOAL_COMPLETED`, `SUCCEEDED`, `CANCELED`, `ABORTED`). |
| `/tracking/session_state` | Backend → UI | `TRANSIENT_LOCAL` / `RELIABLE` / `1` | Trạng thái khóa hành khách (`state`, `locked`, `obs_fresh`, `session_id`, `reason_code`, `target_distance_m`, `target_bearing_rad`). |
| `/voice/ui_request` | UI → Backend | `VOLATILE` / `RELIABLE` / `10` | Cổng nhận lệnh chính thức từ UI (`navigate_id`, `text_nlu`, `cancel`, `replace_id`, `pause`, `resume`). |
| `/voice/text` | UI/STT → `intent_node` | `VOLATILE` / `RELIABLE` / `10` | Hỗ trợ cả chuỗi tiếng Việt thuần và JSON `{ "text", "client_request_id", "source": "ui" }`. UI ưu tiên gửi qua `/voice/ui_request` (`type: "text_nlu"`), node sẽ tự chuyển tiếp sang `/voice/text` để qua `intent_node` thật. |
| `/voice/feedback` | Backend → UI | `VOLATILE` / `RELIABLE` / `10` | Luồng sự kiện tức thời (`ANNOUNCING`, `STARTING`, `NAVIGATING`, `REJECTED`, `SUCCEEDED`, `FAILED`, `CANCELED`) có kèm `client_request_id` & `request_id`. |

> [!IMPORTANT]
> Các client kết nối muộn (late-join) hoặc kết nối lại (reconnect) **phải** subscribe `/voice/places_catalog`, `/voice/ui_status`, `/voice/nav_state`, và `/tracking/session_state` với `DurabilityPolicy.TRANSIENT_LOCAL` và `ReliabilityPolicy.RELIABLE` để nhận ngay snapshot mới nhất mà không cần chờ sự kiện mới.

---

## 4. Lấy danh mục điểm đến (Read-only Catalog)

Subscribe `/voice/places_catalog` (`TRANSIENT_LOCAL`, `RELIABLE`, `depth=1`).

Ví dụ payload:
```json
{
  "schema_version": "1.0",
  "read_only": true,
  "source_file": "places_sim.json",
  "default_frame_id": "map",
  "stamp": {"sec": 42, "nanosec": 120000000},
  "count": 10,
  "places": [
    {
      "id": "gate_15",
      "name": "Cổng số 15",
      "description": "Cổng khởi hành số 15",
      "category": "gate",
      "enabled": true,
      "frame_id": "map",
      "x": 2.0,
      "y": -0.5,
      "yaw": 0.0,
      "aliases": ["cổng 15", "cổng số 15", "gate 15", "cửa 15"]
    }
  ],
  "categories": [
    {
      "id": "toilet",
      "name": "Nhà vệ sinh",
      "description": "Chọn nhà vệ sinh gần nhất theo độ dài đường đi",
      "enabled": true,
      "members": ["toilet_north", "toilet_south"]
    }
  ]
}
```

- UI chỉ hiển thị các mục có `enabled: true` (hoặc làm mờ mục `enabled: false`).
- `x`, `y`, `yaw`, `frame_id` **chỉ dùng để vẽ bản đồ/ghim trên UI**; khi gửi lệnh điều hướng, UI **chỉ được gửi `destination_id`** (không gửi tọa độ thô).

---

## 5. Gửi yêu cầu từ UI (`/voice/ui_request`)

Mọi yêu cầu bắt buộc có `client_request_id` (chuỗi duy nhất phía client) và `type`.

### 5.1 Chọn điểm đến theo ID (`navigate_id`)
```json
{
  "client_request_id": "ui-req-001",
  "type": "navigate_id",
  "destination_id": "gate_15"
}
```
- **Chặn đổi đích ngoài ý muốn (Busy Guard):** Nếu robot đang không ở `IDLE` (vd: đang `NAVIGATING` hoặc `ANNOUNCING`), `navigate_id` sẽ bị từ chối với `event="REJECTED"`, `status="BUSY_MISSION_ACTIVE"` (trừ khi gửi `type: "replace_id"` hoặc đặt `allow_replace: true` tường minh).
- Nếu `enable_escort=true` và hành khách chưa khóa (`locked=false` hoặc `state != "LOCKED_WAIT_DESTINATION"`), yêu cầu bị từ chối với `event="REJECTED"`, `status="ESCORT_NOT_LOCKED"` (hoặc `ESCORT_NO_HEARTBEAT`, `ESCORT_OBSERVATION_STALE`, ...).

### 5.2 Gửi câu lệnh tiếng Việt qua NLU thật (`text_nlu`)
```json
{
  "client_request_id": "ui-req-002",
  "type": "text_nlu",
  "text": "Dẫn tôi tới cổng 15"
}
```
- `nav_command_node` chuyển tiếp sang `/voice/text` kèm `client_request_id`, `source: "ui"`, `allow_replace: false` để `intent_node` (`NluEngine`) phân tích và phát `/voice/intent`.
- Nếu câu không hợp lệ/bị phủ định (`unknown` / `negated`), `intent_node` phát `action: "nlu_rejected"` và UI nhận `event="REJECTED"`, `status="UNKNOWN_INTENT"` (hoặc `"NEGATED_COMMAND"`) khớp đúng `client_request_id`.

### 5.3 Hủy chuyến (`cancel`) & Đổi điểm đến (`replace_id`)
```json
{"client_request_id": "ui-req-003", "type": "cancel"}
```
```json
{"client_request_id": "ui-req-004", "type": "replace_id", "destination_id": "gate_14"}
```

### 5.4 Tạm dừng / Tiếp tục (`pause` / `resume`)
- Chỉ sử dụng **một trạng thái `PAUSED`** cho tạm dừng chủ động (không dùng `PAUSING`), kèm trường `pause_confirmed` (`boolean`) trong `/voice/ui_status`, `/voice/nav_state` và `/tracking/session_state`:
  - `mission_state == "PAUSED"` và `pause_confirmed == false`: robot đã chặn chuyển động ngay nhưng đang chờ mục tiêu Nav2 cũ kết thúc hoàn toàn; **chưa được phép tiếp tục** (mọi lệnh `resume` bị từ chối với `PAUSE_NOT_CONFIRMED` hoặc `UNCONFIRMED_TERMINAL_PENDING` và không tự lưu để chạy sau).
  - `mission_state == "PAUSED"` và `pause_confirmed == true`: mục tiêu Nav2 cũ đã kết thúc xác nhận; cho phép xét lệnh `resume`.
- Ở chế độ `enable_escort: false`: `pause` và `resume` hoạt động bình thường theo `PAUSED` + `pause_confirmed`.
- Ở chế độ `enable_escort: true`: `pause` và `resume` được hỗ trợ đầy đủ (`supported_actions` bao gồm `pause`, `resume`). Lệnh `pause` chuyển nhiệm vụ sang `PAUSED` (`pause_confirmed=false` → `true` sau terminal) mà vẫn giữ phiên khóa hành khách, đóng motion gate về vận tốc 0 ngay lập tức và không tự chạy lại khi hành khách quay lại; đổi đích trong lúc `PAUSED` giữ nguyên trạng thái `PAUSED`; lệnh `resume` chỉ được chấp nhận khi `pause_confirmed == true` và phiên khóa, quan sát, khoảng cách, FOV, Velocity Guard và Velocity Watchdog đều hợp lệ (nếu không thỏa, bị từ chối với `event="REJECTED"`, `status="ESCORT_RESUME_<REASON>"` và giữ nguyên `PAUSED`). Danh sách hành động khả dụng được công bố động trong `supported_actions` của `/voice/ui_status`.

---

## 6. Chống gửi trùng (Idempotency) & Kết nối lại (Reconnect)

1. **Idempotency:** Nếu UI gửi lại đúng `client_request_id` đã xử lý trước đó (kể cả khi thành công, đang chạy, hay đã bị từ chối), backend **không** gửi goal thứ 2 tới Nav2 mà phát lại kết quả đã lưu trong cache trên `/voice/feedback` (có `"duplicate": true`) và cập nhật `/voice/ui_status`.
2. **Đọc kết quả chuyến đi cuối sau khi Reconnect:** Khi chuyến đi kết thúc (`SUCCEEDED`, `CANCELED`, `ABORTED`), `nav_command_node` quay về `mission_state: "IDLE"` nhưng **giữ lại** `last_terminal_mission` trên cả `/voice/ui_status` và `/voice/nav_state` (`TRANSIENT_LOCAL`), đồng thời giữ 20 yêu cầu gần nhất trong `recent_requests` của `/voice/ui_status`.

Ví dụ `/voice/ui_status` sau khi chuyến đi bị safety abort do mất dấu hành khách:
```json
{
  "schema_version": "1.0",
  "mission_state": "IDLE",
  "enable_escort": true,
  "supported_actions": ["navigate_id", "text_nlu", "cancel", "replace_id"],
  "active_mission": null,
  "last_terminal_mission": {
    "mission_id": "mis_1732710005000_1",
    "client_request_id": "ui-req-001",
    "request_id": "ui-req-001",
    "destination_id": "gate_15",
    "destination_name": "Cổng số 15",
    "session_id": "sess-1732710000-1",
    "goal_attempt_id": "goal_1732710006000_1",
    "nav2_uuid": "a1b2c3d4e5f6...",
    "status": "CANCELED",
    "reason": "ESCORT_SAFETY_ABORT",
    "abort_request_id": "abort_1732710020000_1",
    "finished_at": 1732710021.5
  },
  "recent_requests": [
    {
      "client_request_id": "ui-req-001",
      "action": "navigate",
      "event": "CANCELED",
      "status": "ESCORT_SAFETY_ABORT",
      "mission_id": "mis_1732710005000_1",
      "goal_attempt_id": "goal_1732710006000_1",
      "nav2_uuid": "a1b2c3d4e5f6...",
      "session_id": "sess-1732710000-1",
      "destination_id": "gate_15",
      "destination_name": "Cổng số 15",
      "abort_request_id": "abort_1732710020000_1"
    }
  ]
}
```


---

## 7. Quản trị điểm đến (Admin CRUD trên catalog mô phỏng)

### 7.1 Kiến trúc phân quyền & Giả định tin cậy ở biên ROS
- **Web Gateway** xác thực phiên người dùng và kiểm tra vai trò **Admin ở phía server** (session/JWT của gateway). Gateway **tuyệt đối không** tin cờ `"is_admin": true` do trình duyệt gửi lên.
- **Biên ROS 2 DDS** chạy trong mạng nội bộ tin cậy không có user auth riêng; Gateway chỉ phát lên `/voice/places_admin_request` khi đã xác thực quyền Admin ở server và gắn `"gateway_asserted_admin": true`. `nav_command_node` từ chối mọi yêu cầu thiếu `gateway_asserted_admin: true` (`FORBIDDEN_ADMIN_REQUIRED`).
- Phạm vi ghi mặc định chỉ mở cho catalog mô phỏng (`places_sim.json`, `admin_write_enabled: true`); catalog robot thật (`places.json`) ở chế độ chỉ đọc (`CATALOG_READ_ONLY`).

### 7.2 Topic, QoS & Trường `map_id` / `revision` trên `/voice/places_catalog`
- `/voice/places_catalog` (`TRANSIENT_LOCAL` / `RELIABLE` / `depth=1`) bổ sung:
  - `"map_id"`: `"turtlebot3_world"`
  - `"revision"`: số nguyên tăng dần (`1, 2, 3, ...`) sau mỗi lần ghi thành công
  - `"admin_write_enabled"`: `true` / `false`
- **Request topic:** `/voice/places_admin_request` (`std_msgs/msg/String` JSON, `VOLATILE` / `RELIABLE` / `depth=10`)
- **Result topic:** `/voice/places_admin_result` (`std_msgs/msg/String` JSON, `VOLATILE` / `RELIABLE` / `depth=10`)

### 7.3 Ví dụ Request / Response dùng trực tiếp

#### Tạo điểm mới (`create`)
```json
{
  "client_request_id": "adm-create-001",
  "gateway_asserted_admin": true,
  "map_id": "turtlebot3_world",
  "expected_revision": 1,
  "operation": "create",
  "destination_id": "demo_lounge",
  "place": {
    "name": "Phòng chờ tạm",
    "description": "Điểm demo quy ước",
    "category": "gate",
    "aliases": ["phòng chờ tạm", "demo lounge"],
    "enabled": true,
    "x": 1.2,
    "y": 0.4,
    "yaw": 0.0
  }
}
```
Response trên `/voice/places_admin_result`:
```json
{
  "schema_version": "1.0",
  "client_request_id": "adm-create-001",
  "ok": true,
  "status": "OK",
  "message": "Đã cập nhật điểm demo_lounge (revision=2).",
  "operation": "create",
  "destination_id": "demo_lounge",
  "map_id": "turtlebot3_world",
  "revision": 2,
  "reachability_checked": true,
  "duplicate": false
}
```

#### Sửa tên / vị trí / hướng (`update`, giữ nguyên `destination_id`)
```json
{
  "client_request_id": "adm-upd-001",
  "gateway_asserted_admin": true,
  "map_id": "turtlebot3_world",
  "expected_revision": 2,
  "operation": "update",
  "destination_id": "demo_lounge",
  "place": {
    "name": "Phòng chờ A",
    "aliases": ["phòng chờ a"],
    "x": 1.4,
    "y": -0.2,
    "yaw": 1.57
  }
}
```

#### Vô hiệu hóa / Bật lại (`set_enabled`) & Xóa (`delete`)
```json
{
  "client_request_id": "adm-dis-001",
  "gateway_asserted_admin": true,
  "map_id": "turtlebot3_world",
  "expected_revision": 3,
  "operation": "set_enabled",
  "destination_id": "demo_lounge",
  "enabled": false
}
```
```json
{
  "client_request_id": "adm-del-001",
  "gateway_asserted_admin": true,
  "map_id": "turtlebot3_world",
  "expected_revision": 4,
  "operation": "delete",
  "destination_id": "demo_lounge"
}
```

#### Mã lỗi thường gặp trên `/voice/places_admin_result` (`ok: false`)
- `FORBIDDEN_ADMIN_REQUIRED`: thiếu xác nhận Admin từ gateway.
- `CATALOG_READ_ONLY`: đang chạy catalog robot thật (`places.json`).
- `MAP_ID_MISMATCH`: `map_id` không khớp bản đồ đang chạy.
- `REVISION_CONFLICT`: hai Admin sửa cùng `expected_revision`; cần đọc lại `revision` mới từ `/voice/places_catalog`.
- `TARGET_IN_ACTIVE_MISSION`: đang điều hướng tới chính `destination_id` này.
- `OUT_OF_MAP_BOUNDS` / `UNKNOWN_MAP_CELL` / `OCCUPIED_MAP_CELL` / `TOO_CLOSE_TO_OBSTACLE` / `UNREACHABLE_DESTINATION`: vị trí không hợp lệ hoặc Nav2 không lập được đường.
- `PERSISTENCE_FAILED`: lỗi ghi đĩa; catalog cũ vẫn được giữ nguyên.


---

## 8. Điều khiển tay kiểu Nhấn–Giữ (Hold-to-Drive, không có nút chuyển chế độ)

### 8.1 Nguyên tắc vận hành & An toàn
- **Không có nút chuyển chế độ / xin quyền / trả quyền:** Khi robot rảnh và đủ điều kiện (`manual_drive.available == true`), Admin nhấn giữ một nút hướng trên UI thì xe chạy ngay; nhả nút thì xe dừng ngay.
- **Định nghĩa D-pad (chỉ tiến & quay):** Trong chuỗi an toàn escort (`linear.y = 0.0`, `linear.x >= 0.0`), `rotate_left` là **quay trái tại chỗ (`angular.z > 0`)**, `rotate_right` là **quay phải tại chỗ (`angular.z < 0`)** — **không** đi ngang (`linear.y`) và **không** lùi mù. UI phải hiển thị đúng nghĩa này theo `manual_drive.directions` từ `/voice/ui_status`.
- **Duy nhất Collision Monitor phát `/cmd_vel`:** Mọi lệnh lái tay đều đi qua chuỗi `/voice/manual_drive` → `nav_command_node` (phân xử) → `/tracking/manual_teleop_cmd` → `escort_velocity_guard` (`0.35 s` deadman + kẹp `max_linear_x=0.30, max_angular_z=0.20`) → `escort_velocity_watchdog` (`0.15 s`) → `collision_monitor` (chặn vật cản) → `/cmd_vel`.
- **Phân quyền:** Gateway xác thực role Admin phía server và gắn `"gateway_asserted_admin": true`. Cơ chế khóa phiên giữ quyền nội bộ theo `(admin_id, press_id)` hoàn toàn trong suốt với người dùng.

### 8.2 Công bố trạng thái sẵn sàng (`/voice/ui_status` & `/voice/nav_state`)
Cả hai topic `TRANSIENT_LOCAL` đều công bố khối `manual_drive`:
```json
"manual_drive": {
  "supported": true,
  "available": false,
  "lock_reason": "ESCORT_SESSION_ACTIVE",
  "active": false,
  "active_admin_id": null,
  "active_press_id": null,
  "hold_timeout_sec": 0.35,
  "directions": {
    "forward": {"linear_x": 0.25, "angular_z": 0.0, "label": "Tiến"},
    "rotate_left": {"linear_x": 0.0, "angular_z": 0.20, "label": "Quay trái (CCW)"},
    "rotate_right": {"linear_x": 0.0, "angular_z": -0.20, "label": "Quay phải (CW)"},
    "forward_left": {"linear_x": 0.20, "angular_z": 0.18, "label": "Tiến + Quay trái"},
    "forward_right": {"linear_x": 0.20, "angular_z": -0.18, "label": "Tiến + Quay phải"},
    "stop": {"linear_x": 0.0, "angular_z": 0.0, "label": "Dừng"}
  },
  "note": "rotate_left/rotate_right quay tại chỗ (angular.z), không đi ngang (linear.y=0)."
}
```
- **Các giá trị `lock_reason` khi `available == false`:**
  - `MISSION_RESOLVING`, `MISSION_ANNOUNCING`, `MISSION_STARTING`, `MISSION_NAVIGATING`, `MISSION_PAUSED`, `MISSION_CANCELING`: đang trong chuyến (kể cả khi đang tạm dừng hoặc dừng chờ khách, `odom == 0`).
  - `UNRESOLVED_GOALS_PENDING`: goal cũ chưa xác nhận terminal.
  - `ESCORT_SESSION_ACTIVE`: hành khách đã giơ tay khóa phiên hoặc đang chọn đích (`LOCKED_WAIT_DESTINATION`).
  - `ROBOT_STILL_MOVING`: chuyến vừa kết thúc nhưng `/odom` chưa dừng hẳn (`> 0.03 m/s`).

### 8.3 Hợp đồng Nhấn / Giữ / Nhả (`/voice/manual_drive` → `/voice/manual_drive_result`)
- **Topic gửi:** `/voice/manual_drive` (`std_msgs/msg/String` JSON, `VOLATILE` / `RELIABLE` / `depth=10`)
- **Topic phản hồi:** `/voice/manual_drive_result` (`std_msgs/msg/String` JSON, `VOLATILE` / `RELIABLE` / `depth=10`)
- **Nhịp giữ khuyến nghị:** gửi `action: "press"` (`seq: 1`) ngay khi nhấn giữ, lặp `action: "hold"` mỗi **`100 ms` (10 Hz)** với `seq` tăng dần (`2, 3, ...`), và gửi `action: "release"` khi nhả.
- **Deadman timeout:** `0.35 s` ở cả `nav_command_node` lẫn `escort_velocity_guard` (nếu mất browser/gateway, xe tự về `0` sau `<= 0.35 s`). Nếu nút bị giữ từ lúc đang khóa, mọi bản tin `hold` sau khi mở khóa đều bị từ chối (`REQUIRE_NEW_PRESS_AFTER_UNLOCK`) cho tới khi Admin nhả và nhấn mới (`press_id` mới).

Ví dụ `press` / `hold` / `release`:
```json
{
  "client_request_id": "drv-101",
  "gateway_asserted_admin": true,
  "admin_id": "admin_alice",
  "press_id": "p-1732971000-1",
  "seq": 1,
  "action": "press",
  "direction": "forward"
}
```
Response trên `/voice/manual_drive_result`:
```json
{
  "schema_version": "1.0",
  "client_request_id": "drv-101",
  "ok": true,
  "status": "DRIVING",
  "message": "Đang lái: forward",
  "admin_id": "admin_alice",
  "press_id": "p-1732971000-1",
  "action": "press"
}
```
Mã từ chối: `FORBIDDEN_ADMIN_REQUIRED`, `MANUAL_DRIVE_BUSY_OTHER_ADMIN`, `ESCORT_SESSION_ACTIVE`, `MISSION_<STATE>`, `UNRESOLVED_GOALS_PENDING`, `REQUIRE_NEW_PRESS_AFTER_UNLOCK`, `NEW_PRESS_REQUIRED`, `STALE_PRESS_ID`, `STALE_SEQUENCE`, `UNSUPPORTED_DIRECTION`.
Nếu gửi lệnh điều hướng (`/voice/ui_request`) trong lúc đang giữ lái tay, điều hướng bị từ chối với `event="REJECTED"`, `status="MANUAL_DRIVE_ACTIVE"`.

## 9. Kích hoạt một lượt nghe bằng Micro từ Web (`/voice/stt_listen_request` → `/voice/stt_listen_result`)

- **Nguyên tắc sở hữu mic:** Chỉ một tiến trình `stt_node` (chạy `mode:=on_demand` mặc định trong `ui_demo_gazebo.launch.py` với `stt_backend:=faster_whisper`, `device:=9`) được phép mở micro ThinkPad và chỉ mở trong thời gian của một lượt nghe, tự đóng ngay khi người dùng dứt câu (`UtteranceSegmenter`) hoặc hết hạn im lặng.
- **Topic gửi từ Gateway:** `/voice/stt_listen_request` (`std_msgs/msg/String` JSON, `VOLATILE / RELIABLE / depth=10`)
```json
{
  "client_request_id": "stt-1733240001-1",
  "action": "start",
  "timeout_sec": 10.0
}
```
  (Gửi `"action": "cancel"` kèm `client_request_id` để hủy lượt nghe đang chạy.)
- **Topic phản hồi về Gateway:** `/voice/stt_listen_result` (`std_msgs/msg/String` JSON, `VOLATILE / RELIABLE / depth=10`)
  - Khi nhận yêu cầu hợp lệ và giữ quyền mic (đang mở stream): `{"schema_version": "1.0", "client_request_id": "stt-1733240001-1", "ok": true, "status": "OPENING", "transcript": "", "published_to_voice_text": false, ...}`
  - Chỉ phát `LISTENING` **sau khi** stream mic ThinkPad đã mở, khởi động và sẵn sàng thu mẫu âm thanh (nếu hủy trong lúc `OPENING`, không phát `LISTENING` / `COMPLETED` / `/voice/text` mà kết thúc bằng `CANCELED`): `{"schema_version": "1.0", "client_request_id": "stt-1733240001-1", "ok": true, "status": "LISTENING", "transcript": "", "published_to_voice_text": false, ...}`
  - Khi nhận dạng xong: `{"schema_version": "1.0", "client_request_id": "stt-1733240001-1", "ok": true, "status": "COMPLETED", "transcript": "cổng trái", "published_to_voice_text": true, ...}` — đồng thời `stt_node` tự đẩy `"cổng trái"` vào `/voice/text` **đúng 1 lần** để đi qua NLU/Voice theo đúng quy tắc phiên/chủ chuyến hiện có.
- **Mã lỗi / trạng thái:** `DUPLICATE_REQUEST` (trùng `client_request_id`), `MIC_BUSY` (đang có lượt nghe khác hoặc đang ở `mode:=mic`), `SILENCE_TIMEOUT` (im lặng quá `timeout_sec`), `NO_SPEECH` (không rõ lời hoặc echo loa), `MIC_DEVICE_ERROR` (không mở được thiết bị thu), `CANCELED`, `INVALID_REQUEST`.
