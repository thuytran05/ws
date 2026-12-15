#!/usr/bin/env python3
"""Quan sát Linorobot2 trên ROS 2 Jazzy. Chạy trong terminal đã source ROS và workspace.

ros2 launch linorobot2_bringup bringup.launch.py 2>&1 | python3 -u kiem_tra_bringup.py

Chương trình chỉ nghe các topic và đọc log, không mở serial, không điều khiển xe,
không chạy thêm Agent. Sau khi tổng kết, vẫn chuyển tiếp log tới khi launch dừng.
Nếu chạy riêng trong terminal, chương trình chỉ theo dõi topic, không có log launch.
"""
import glob
import os
from pathlib import Path
import re
import signal
import statistics
import sys
import tempfile
import threading
import time

TOPICS = ('/imu/data', '/odom/unfiltered', '/odom')
DURATION = 25
ANSI = re.compile(r'\x1b\[[0-?]*[ -/]*[@-~]')
MARKERS = {
    'mở serial': 'running...', 'logger': 'logger setup',
    'phiên XRCE': 'session established', 'tạo lại phiên': 'session re-established',
    'tạo participant': 'participant created', 'tạo datawriter': 'datawriter created',
    'EKF trễ': 'failed to meet update rate', 'không có cổng': 'serial port not found',
    'lỗi mở cổng': 'open device error', 'lỗi IMU': 'imu init failed',
}


def stamp_ns(msg):
    return msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec


class Samples:
    def __init__(self):
        self.recv = []
        self.stamps = []
        self.age = []

    def push(self, t, stamp, now_ns):
        self.recv.append(t)
        self.stamps.append(stamp)
        self.age.append((now_ns - stamp) / 1e6)

    def describe(self, end):
        if not self.recv:
            return 'chưa nhận được bản tin'
        times = self.recv
        seconds = min(5.0, end)
        recent = sum(t >= end - seconds for t in times)
        hz = recent / seconds if seconds > 0 else 0.0
        gaps = [(b - a) * 1000 for a, b in zip(times, times[1:])]
        late = [g for t, g in zip(times, gaps) if t >= times[0] + 3]
        steps = [(b-a)/1e6 for a, b in zip(self.stamps, self.stamps[1:])]
        def biggest(values):
            return f'{max(values):.1f}' if values else 'n/a'
        if gaps:
            largest = gaps.index(max(gaps))
            interval = f'+{times[largest]:.3f}→+{times[largest+1]:.3f}s'
        else:
            interval = 'n/a'
        return (f'{len(times)} mẫu, đầu +{times[0]:.3f}s, cuối +{times[-1]:.3f}s, '
                f'{hz:.1f} Hz trong {seconds:.1f}s cuối, cách mẫu cuối {(end-times[-1])*1000:.0f} ms, '
                f'khoảng nhận lớn nhất {biggest(gaps)} ms lúc {interval} (sau 3s đầu {biggest(late)} ms), '
                f'bước stamp lớn nhất {biggest(steps)} ms, lùi {sum(d < 0 for d in steps)}, '
                f'trùng {sum(d == 0 for d in steps)}, '
                f'giờ máy trừ stamp đầu / trung vị {self.age[0]:.1f} / {statistics.median(self.age):.1f} ms')


def serial_info():
    result = []
    for port in sorted(glob.glob('/dev/ttyACM*')):
        try:
            s = os.stat(port)
            result.append(f'{port} inode={s.st_ino} rw={os.access(port, os.R_OK | os.W_OK)}')
        except OSError:
            result.append(f'{port} vừa thay đổi')
    for link in sorted(glob.glob('/dev/serial/by-id/*')):
        if '/ttyACM' in os.path.realpath(link):
            result.append(f'{link} -> {os.path.realpath(link)}')
    return ', '.join(result) or 'chưa thấy /dev/ttyACM*'


def serial_users():
    """Chỉ đọc liên kết /proc được phép xem. Không truy cập dữ liệu trên cổng."""
    result = set()
    for proc in Path('/proc').glob('[0-9]*'):
        try:
            for fd in (proc / 'fd').iterdir():
                try:
                    dev = os.readlink(fd)
                    if dev.startswith('/dev/ttyACM'):
                        name = (proc / 'comm').read_text().strip()
                        result.add(f'{name} pid={proc.name} {dev}')
                except OSError:
                    continue
        except OSError:
            continue
    return ', '.join(sorted(result)) or 'không thấy tiến trình hoặc không đủ quyền xem'


def report(streams, end, write):
    for topic, samples in streams.items():
        write(f'{topic} | {samples.describe(end)}')
    fresh = {key for key, s in streams.items() if s.recv and end-s.recv[-1] < 1}
    if not fresh:
        write('Không có mẫu mới trong giây cuối. Kiểm tra phiên XRCE, cổng và ROS_DOMAIN_ID trước khi chỉnh EKF.')
    elif not set(TOPICS[:2]).issubset(fresh):
        write('Thiếu đầu vào mới của EKF. Xem riêng publisher và dữ liệu của từng topic thô.')
    elif '/odom' not in fresh:
        write('Hai đầu vào có dữ liệu mới, /odom chưa có mẫu mới. Kiểm tra EKF, thời gian và TF.')
    else:
        write('Có mẫu mới trên cả ba topic. Đối chiếu tốc độ, khoảng trống và thời điểm EKF báo trễ.')
    write('Hz đo tại node quan sát. Giờ máy trừ stamp gồm cả sai lệch đồng hồ và thời gian truyền.')


def open_log():
    name = time.strftime('bringup_%Y%m%d_%H%M%S_')
    for directory in (Path.cwd(), Path(tempfile.gettempdir())):
        try:
            return tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=directory,
                                               prefix=name, suffix='.log', delete=False)
        except OSError:
            continue
    return None


def main():
    if '--help' in sys.argv or '-h' in sys.argv:
        print(__doc__)
        return
    piped = not sys.stdin.isatty()
    start = time.monotonic()
    elapsed = lambda: time.monotonic() - start
    done = threading.Event()
    stop = threading.Event()
    lock = threading.RLock()
    events = {name: [] for name in MARKERS}
    out = open_log()

    def write(line, launch=False):
        nonlocal out
        with lock:
            ts = elapsed()
            clean = ANSI.sub('', line).rstrip()
            if launch:
                for key, marker in MARKERS.items():
                    if marker in clean.lower():
                        events[key].append(ts)
            prefix = f'[+{ts:7.3f}s] '
            print(line.rstrip() if launch else prefix + clean, flush=True)
            if out:
                try:
                    out.write(prefix + clean + '\n')
                    out.flush()
                except OSError as exc:
                    print(f'Không ghi tiếp được log: {exc}', file=sys.stderr)
                    out = None

    def relay():
        try:
            for line in sys.stdin:
                write(line, launch=True)
        finally:
            done.set()

    signal.signal(signal.SIGINT, lambda *_: stop.set())
    filename = out.name if out else 'không tạo được tệp, xem trực tiếp trên màn hình'
    write(f'Log: {filename}')
    if piped:
        sys.stdin.reconfigure(errors='replace')
        threading.Thread(target=relay, daemon=True).start()
    else:
        write('Chạy riêng nên không có log của Agent và EKF. Dùng --help để xem cách chạy kèm launch.')
    write(' '.join(f'{k}={os.getenv(k, "(mặc định)")}' for k in
                   ('ROS_DISTRO', 'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'LINOROBOT2_BASE',
                    'LINOROBOT2_LASER_SENSOR', 'LINOROBOT2_DEPTH_SENSOR')))
    write(serial_info())
    node = None
    initialized = False
    streams = {key: Samples() for key in TOPICS}
    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu
        from nav_msgs.msg import Odometry
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        initialized = True
        node = rclpy.create_node('lino_listener_' + str(os.getpid()), enable_rosout=False,
                                  start_parameter_services=False)
        def listener(topic):
            def receive(msg):
                sample = streams[topic]
                now, stamp, wall = elapsed(), stamp_ns(msg), time.time_ns()
                if not sample.recv:
                    write(f'Mẫu đầu {topic} frame={msg.header.frame_id} stamp={stamp/1e9:.6f} '
                          f'giờ máy trừ stamp={(wall-stamp)/1e6:.1f} ms')
                sample.push(now, stamp, wall)
            return receive
        for key in TOPICS:
            node.create_subscription(Imu if key == TOPICS[0] else Odometry, key,
                                     listener(key), qos_profile_sensor_data)
        write(f'Bắt đầu nghe {DURATION} giây. Nếu chạy riêng, hãy chạy bringup bây giờ.')
        ready = elapsed()
        next_check, inspected, old = ready, False, None
        while elapsed()-ready < DURATION and not stop.is_set() and not done.is_set():
            rclpy.spin_once(node, timeout_sec=0.05)
            now = elapsed()
            if now >= next_check:
                next_check = now + 0.50
                nodes = sorted(n for n in node.get_node_names() if n in ('esp32s3','ekf_filter_node'))
                pubs = {key: sorted(p.node_name for p in node.get_publishers_info_by_topic(key))
                        for key in TOPICS}
                current = (serial_info(), nodes, pubs)
                if current != old:
                    write(f'{current[0]} | node={nodes} | publisher={pubs}')
                    old = current
                if not inspected and now-ready > 6:
                    write('Tiến trình đang mở cổng mà bộ kiểm tra thấy: ' + serial_users())
                    inspected = True
        end = elapsed()
        write('--- Tổng kết thời gian quan sát ---')
        report(streams, end, write)
    except Exception as exc:
        write(f'Không đo được đầy đủ các topic ({type(exc).__name__}): {exc}. Kiểm tra source ROS 2 và workspace.')
    finally:
        if node is not None:
            node.destroy_node()
        if initialized:
            rclpy.try_shutdown()
    if piped:
        with lock:
            for name, times in events.items():
                if times:
                    write(f'{name} | {len(times)} lần, đầu +{times[0]:.3f}s, cuối +{times[-1]:.3f}s')
        if not done.is_set() and not stop.is_set():
            write('Đã đo xong. Log launch vẫn được ghi tới khi bạn dừng bằng Ctrl+C.')
        done.wait()  # Đọc hết log của launch trong lúc các node dừng.
    write(f'Log: {filename}')
    with lock:
        if out:
            out.close()


if __name__ == '__main__':
    main()
