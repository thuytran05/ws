# Ngữ cảnh Môi trường Thực thi và Phần cứng — Airport Robot

## 1. Môi trường Máy Host và Docker Dev Container (CONFIRMED)

| Lớp môi trường | Thông tin đã xác minh | Ghi chú quan trọng |
| --- | --- | --- |
| **Ubuntu Host** | Ubuntu 22.04 LTS (có thể có ROS 2 Humble cài sẵn tại `/opt/ros/humble`) | Humble **không phải** distro mục tiêu của project. Toàn bộ hệ thống robot (bao gồm cả micro-ROS firmware) dùng **ROS 2 Jazzy**. Không chạy lệnh ROS 2 Jazzy trực tiếp trên host. |
| **PlatformIO (Host)** | `/home/thuytran/.platformio/penv/bin/pio` — PlatformIO Core `6.2.0` | Không mặc định firmware đang build bằng Humble. Khi có nhiệm vụ build/upload sau này, xác minh `ROS_DISTRO=jazzy` cùng dependency và cache micro-ROS thực tế. |
| **Docker Dev Container** | Container `thirsty_ishizaka` (từ `ws/.devcontainer/devcontainer.json`), Ubuntu 24.04, ROS 2 **Jazzy**, Python 3.12 | Mount `/home/thuytran/ws` <-> `/home/ws`, `--net=host`, `--privileged`, mount `/dev`, `/dev/dri`, `/tmp/.X11-unix`. |
| **Biến ROS 2 Container** | `ROS_DOMAIN_ID=0`, `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` | Overlay thống nhất duy nhất: `/home/ws/install/setup.bash` (đã hợp nhất `person_tracking` và các gói khác vào `build/`, `install/`, `log/`). |
| **Container phụ trợ khác** | `airport_guide_backend`, `airport_guide_frontend` | Dịch vụ UI, không phải container ROS 2 Dev Container. |

### Lưu ý về Rule cũ `ws/src/.agent/rules/workspace.md`
- Rule cũ của phân hệ voice yêu cầu chạy ROS trực tiếp trong terminal của VS Code Dev Container (không dùng `docker exec`).
- Trong dự án Antigravity Local mở trên host:
  - Khi thao tác bên trong Dev Container: chạy lệnh ROS trực tiếp.
  - Khi cần thao tác tích hợp từ host (và được phép dùng Docker): chỉ dùng `docker exec` vào đúng container đang chạy có mount khớp `/home/thuytran/ws` -> `/home/ws`. Không sửa hoặc ghi đè `ws/src/.agent/rules/workspace.md`.

## 2. Thông số Phần cứng Robot (CONFIRMED từ `esp32s3_config.h` & `platformio.ini`)

- **Vi điều khiển:** ESP32-S3 N16R8 (`board = esp32-s3-devkitc-1`, `f_flash = 80MHz`, `flash_mode = qio`, `-D ARDUINO_USB_CDC_ON_BOOT`).
- **Cổng giao tiếp micro-ROS & Timing:** Serial USB Native `/dev/ttyACM0`, baudrate `921600`, node name `esp32s3`. Trong `firmware.ino`, `#define CONTROL_TIMER 20` tồn tại ở dòng 79, nhưng timer thực tế được khởi tạo tại dòng 415–419 qua `const unsigned int control_timeout = 20;` và `RCL_MS_TO_NS(control_timeout)` (dự kiến 50 Hz cho `/odom/unfiltered` và `/imu/*`; `/battery` dùng `BATTERY_TIMER = 2000` ms ~ `0.5 Hz`). Phân biệt chu kỳ cấu hình với tần số đo thực tế.
- **Hệ truyền động:** Mecanum 4 bánh (`LINO_BASE MECANUM`), 2 mạch cầu H L298N (`USE_GENERIC_2_IN_MOTOR_DRIVER`, `USE_SHORT_BRAKE`).
  - Đường kính bánh: `WHEEL_DIAMETER = 0.097` m.
  - Khoảng cách trái–phải: `LR_WHEELS_DISTANCE = 0.205` m; trước–sau: `FR_WHEELS_DISTANCE = 0.178` m.
  - `MOTOR_MAX_RPM = 150`, `MAX_RPM_RATIO = 0.85`, `PWM_BITS = 8` (0..255), `PWM_FREQUENCY = 20000` Hz.
  - CPR từng bánh: M1=`1240`, M2=`1240`, M3=`1442`, M4=`1559`.
  - Chiều đảo: `ENCODER_INV = [false, true, false, false]`, `MOTOR_INV = [false, true, true, false]`.
  - PID: M1/M2/M4 `(4.0, 0.5, 0.01)`, M3 `(3.85, 0.5, 0.01)`.
- **Pinout GPIO ESP32-S3:**
  - Encoder: M1(`5, 4`), M2(`7, 6`), M3(`40, 1`), M4(`39, 47`).
  - L298N (PWM / INA / INB): M1(`10 / 12 / 11`), M2(`13 / 14 / 15`), M3(`21 / 42 / 41`), M4(`18 / 16 / 17`).
  - IMU GY-85 (`USE_GY85_IMU`): I2C `SDA_PIN = 8`, `SCL_PIN = 9`, `Wire.setClock(400000)`.
  - Pin ADC: `BATTERY_PIN = 2`. **Thông số hiệu chỉnh chính thức đã được người dùng xác nhận (`CONFIRMED`):** `#define BATTERY_ADJUST(v) ((v) * ((68 + 20) / 20) / 1020.25)` (hiện ở trạng thái Git chưa commit — **giữ nguyên `1020.25`**, không tự động khôi phục về `1000.0`).
- **Cảm biến & Ngoại vi phía ROS 2 (`ws`):**
  - LiDAR 2D: package `sllidar_ros2` (untracked trong `ws/src/sllidar_ros2/`).
  - Camera RGB-D gắn phía sau: Orbbec Astra (`ros2_astra_camera`).
  - Âm thanh trong container: `/dev/snd` mount, Faster-Whisper (`small`, `cpu`, `int8`, `vi`, `device=9`), Vosk (`/opt/vosk/vosk-model-small-vn-0.4`), Piper (`/opt/piper/vi_VN-vais1000-medium.onnx` + `paplay`).
