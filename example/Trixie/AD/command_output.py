"""PWMの単一書き込みスレッド。待機中の指令は常に最新版で置き換える。"""

import math
import threading
import time


class CommandOutput:
    def __init__(self, vehicle, timeout=0.25):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("command timeout must be finite and positive")
        self.vehicle = vehicle
        self.timeout = timeout
        self.condition = threading.Condition()
        self.pending = None
        self.last_submit = None
        self.closed = False
        self.error = None
        self.write_ms = self.delay_ms = 0.0
        self.completed_at = None
        self.thread = threading.Thread(target=self.run, daemon=True, name="ad-pwm")

    def submit(self, steering, throttle):
        if not all(math.isfinite(value) and -1 <= value <= 1
                   for value in (steering, throttle)):
            raise ValueError("steering and throttle must be finite values in [-1, 1]")
        with self.condition:
            if self.error:
                raise RuntimeError(f"PWM: {self.error}")
            if self.closed:
                raise RuntimeError("CommandOutput is closed")
            self.last_submit = time.monotonic()
            self.pending = (steering, throttle, self.last_submit)
            self.condition.notify()

    def snapshot(self):
        with self.condition:
            if self.error:
                raise RuntimeError(f"PWM: {self.error}")
            age_ms = (0.0 if self.completed_at is None else
                      (time.monotonic() - self.completed_at) * 1000)
            return self.write_ms, self.delay_ms, age_ms

    def run(self):
        try:
            while True:
                with self.condition:
                    while not self.closed:
                        remaining = (None if self.last_submit is None else
                                     self.last_submit + self.timeout - time.monotonic())
                        if remaining is not None and remaining <= 0:
                            raise RuntimeError("command watchdog timeout")
                        if self.pending is not None:
                            break
                        self.condition.wait(remaining)
                    if self.closed:
                        break
                    steering, throttle, submitted = self.pending
                    self.pending = None
                # I2C通信中はロックしない。制御側は最新指令を上書きできる。
                started = time.monotonic()
                self.vehicle.SendCommand(steering, throttle)
                finished = time.monotonic()
                with self.condition:
                    self.write_ms = (finished - started) * 1000
                    self.delay_ms = (finished - submitted) * 1000
                    self.completed_at = finished
        except Exception as error:
            with self.condition:
                self.error = str(error) or type(error).__name__
        finally:
            # close後の保留指令を破棄し、最後のPWM書き込みを必ず停止にする。
            try:
                self.vehicle.Stop()
            except Exception as error:
                with self.condition:
                    self.error = self.error or str(error) or type(error).__name__

    def close(self):
        with self.condition:
            self.closed = True
            self.pending = None
            self.condition.notify_all()
        if self.thread.ident is not None:
            # 書き込み中のI2CとStopを競合させない。OSのI2C完了を待つ。
            self.thread.join()
        self.snapshot()
