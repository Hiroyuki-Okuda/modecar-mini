"""Linuxジョイスティックの入力取得と手動指令の上書き。"""

import os
from pathlib import Path
import select
import struct
import sys
import threading
import time
from dataclasses import dataclass

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "PWM"))
from joystick_input import JOYSTICK_DEADZONE, axis_to_duty


@dataclass(frozen=True)
class JoyconState:
    x: int
    y: int
    enabled: bool
    received_at: float | None
    error: str | None

    def override(self, steering, throttle, deadzone):
        # ボタンは自動駆動のみを許可し、手動入力は独立して優先する。
        if not self.enabled:
            throttle = 0
        if abs(max(-1.0, min(1.0, self.x / 32767))) > deadzone:
            steering = axis_to_duty(self.x, deadzone=deadzone)
        if abs(max(-1.0, min(1.0, self.y / 32767))) > deadzone:
            throttle = axis_to_duty(self.y, invert=True, deadzone=deadzone)
        return steering, throttle


class Joycon:
    """Linux joystick API。ボタン番号・軸番号は0始まり。"""

    EVENT = struct.Struct("IhBB")
    BUTTON, AXIS, INIT = 0x01, 0x02, 0x80

    # UTIL/joycon_test.pyのアナログ1=Linux軸0、アナログ4=Linux軸4。
    def __init__(self, path, button=0, x_axis=0, y_axis=4):
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.button, self.x_axis, self.y_axis = button, x_axis, y_axis
        self.x = self.y = 0
        self.enabled = False
        self.buffer = bytearray()
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.received_at = self.error = None
        self.thread = threading.Thread(target=self.run, daemon=True, name="ad-joycon")

    def start(self):
        self.thread.start()

    def snapshot(self):
        with self.lock:
            return JoyconState(self.x, self.y, self.enabled, self.received_at, self.error)

    def run(self):
        try:
            while not self.stop_event.is_set():
                readable, _, _ = select.select([self.fd], [], [], 0.02)
                if readable:
                    self.poll()
        except (OSError, RuntimeError, ValueError) as error:
            self.fail(error)

    def fail(self, error):
        with self.lock:
            self.enabled = False
            self.x = self.y = 0
            self.error = f"ジョイコン切断・読み取り失敗: {error}"

    def poll(self):
        try:
            for _ in range(8):
                readable, _, _ = select.select([self.fd], [], [], 0)
                if not readable:
                    break
                try:
                    data = os.read(self.fd, self.EVENT.size * 512)
                except BlockingIOError:
                    break
                if not data:
                    raise OSError("joystick disconnected")
                self.feed(data)
        except OSError as error:
            self.fail(error)
            raise RuntimeError(f"ジョイコン切断・読み取り失敗: {error}") from error

    def feed(self, data):
        with self.lock:
            self.buffer.extend(data)
            size = len(self.buffer) // self.EVENT.size * self.EVENT.size
            for _, value, event_type, number in self.EVENT.iter_unpack(self.buffer[:size]):
                event_type &= ~self.INIT
                if event_type == self.BUTTON and number == self.button:
                    self.enabled = bool(value)
                elif event_type == self.AXIS and number == self.x_axis:
                    self.x = value
                elif event_type == self.AXIS and number == self.y_axis:
                    self.y = value
                else:
                    continue
                self.received_at = time.monotonic()
            del self.buffer[:size]

    def override(self, steering, throttle, deadzone):
        return self.snapshot().override(steering, throttle, deadzone)

    def close(self):
        self.stop_event.set()
        if self.thread.ident is not None:
            self.thread.join()
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None
