import json
import sys
import threading
import time
import types

import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from std_msgs.msg import String

from airport_robot_voice.stt_node import SttNode


@pytest.fixture(scope='module', autouse=True)
def ros_ctx():
    rclpy.init()
    yield
    rclpy.shutdown()


def _wait_until(pred, timeout=4.0, step=0.02):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if pred():
            return True
        time.sleep(step)
    return pred()


def test_stt_cancel_while_opening_and_device_error(monkeypatch):
    events = []
    stream_entered = threading.Event()
    stream_exited = threading.Event()
    allow_enter = threading.Event()

    class FakeStream:
        def __init__(self, **kwargs):
            self.active = True
            self.callback = kwargs.get('callback')
            events.append('stream_init')

        def __enter__(self):
            stream_entered.set()
            allow_enter.wait(timeout=1.0)
            events.append('stream_enter_done')
            if self.callback:
                self.callback(b'\x00' * 640, 320, None, None)
            return self

        def __exit__(self, exc_type, exc, tb):
            stream_exited.set()
            events.append('stream_exit')
            return False

    fake_sd = types.SimpleNamespace(RawInputStream=FakeStream)
    monkeypatch.setitem(sys.modules, 'sounddevice', fake_sd)

    node = SttNode()
    node.mode = 'on_demand'
    node.stt_backend = 'vosk'
    node.test_wav_file = ''
    node.device = 9

    results = []
    texts = []
    sub_res = node.create_subscription(
        String, '/voice/stt_listen_result', lambda m: results.append(json.loads(m.data)), 20
    )
    sub_txt = node.create_subscription(
        String, '/voice/text', lambda m: texts.append(m.data), 20
    )

    ex = SingleThreadedExecutor()
    ex.add_node(node)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()

    try:
        # 1) Cancel while RawInputStream.__enter__ is still blocking (OPENING)
        node.on_listen_request(String(data=json.dumps({
            'client_request_id': 'open-cancel-1',
            'action': 'start',
            'timeout_sec': 3.0,
        })))
        assert _wait_until(lambda: any(r['client_request_id'] == 'open-cancel-1' and r['status'] == 'OPENING' for r in results))
        assert stream_entered.wait(timeout=2.0)

        # Concurrent start while opening -> MIC_BUSY
        node.on_listen_request(String(data=json.dumps({
            'client_request_id': 'open-busy-1',
            'action': 'start',
            'timeout_sec': 3.0,
        })))
        assert _wait_until(lambda: any(r['client_request_id'] == 'open-busy-1' and r['status'] == 'MIC_BUSY' for r in results))

        # Cancel during OPENING
        node.on_listen_request(String(data=json.dumps({
            'client_request_id': 'open-cancel-1',
            'action': 'cancel',
        })))
        allow_enter.set()
        assert stream_exited.wait(timeout=2.0)
        assert _wait_until(lambda: any(r['client_request_id'] == 'open-cancel-1' and r['status'] == 'CANCELED' for r in results))

        r1_statuses = [r['status'] for r in results if r['client_request_id'] == 'open-cancel-1']
        assert r1_statuses == ['OPENING', 'CANCELED']
        assert texts == []

        # 2) Device open error -> MIC_DEVICE_ERROR, no LISTENING, lock released
        class ErrorStream:
            def __init__(self, **kwargs):
                pass
            def __enter__(self):
                raise RuntimeError('Device unavailable')
            def __exit__(self, exc_type, exc, tb):
                return False

        fake_sd.RawInputStream = ErrorStream
        node.on_listen_request(String(data=json.dumps({
            'client_request_id': 'err-1',
            'action': 'start',
            'timeout_sec': 2.0,
        })))
        assert _wait_until(lambda: any(r['client_request_id'] == 'err-1' and r['status'] == 'MIC_DEVICE_ERROR' for r in results))
        err_statuses = [r['status'] for r in results if r['client_request_id'] == 'err-1']
        assert err_statuses == ['OPENING', 'MIC_DEVICE_ERROR']

        # 3) Retry after error works and emits OPENING -> LISTENING after stream callback
        fake_sd.RawInputStream = FakeStream
        allow_enter.set()
        node.on_listen_request(String(data=json.dumps({
            'client_request_id': 'ok-1',
            'action': 'start',
            'timeout_sec': 1.0,
        })))
        assert _wait_until(lambda: any(r['client_request_id'] == 'ok-1' and r['status'] == 'LISTENING' for r in results))
        assert _wait_until(lambda: any(r['client_request_id'] == 'ok-1' and r['status'] == 'SILENCE_TIMEOUT' for r in results), timeout=3.0)
        ok_statuses = [r['status'] for r in results if r['client_request_id'] == 'ok-1']
        assert ok_statuses == ['OPENING', 'LISTENING', 'SILENCE_TIMEOUT']
    finally:
        node._running = False
        ex.shutdown()
        node.destroy_subscription(sub_res)
        node.destroy_subscription(sub_txt)
        node.destroy_node()
