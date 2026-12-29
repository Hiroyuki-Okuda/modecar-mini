"""ModecarMiniの車両設定・LIDAR取得・正規化指令からPWMへの変換。"""

import math
import multiprocessing
from pathlib import Path
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "PWM"))
sys.path.insert(0, str(ROOT / "LIDAR"))
import setting
from lidar_config import configure_lidar
from motor_interactive import steering_pwm, throttle_pwm


def validate_vehicle_settings():
    """PWM/setting.pyの車体・LIDAR設定を起動前に検査する。"""
    if not setting.LIDAR_PORT:
        raise ValueError("LIDAR_PORT must not be empty")
    for name in ("LIDAR_BAUDRATE", "LIDAR_SCAN_FREQUENCY", "LIDAR_SAMPLE_RATE",
                 "LIDAR_MAX_RANGE", "LIDAR_MIN_RANGE", "VEHICLE_CORRIDOR_HALF_WIDTH"):
        value = getattr(setting, name)
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    if setting.LIDAR_MIN_RANGE >= setting.LIDAR_MAX_RANGE:
        raise ValueError("LIDAR_MIN_RANGE must be less than LIDAR_MAX_RANGE")
    if not all(math.isfinite(value) for value in
               (setting.LIDAR_FRONT_ANGLE, setting.LIDAR_MIN_ANGLE, setting.LIDAR_MAX_ANGLE)):
        raise ValueError("LIDAR angles must be finite")
    if setting.LIDAR_MIN_ANGLE >= setting.LIDAR_MAX_ANGLE:
        raise ValueError("LIDAR_MIN_ANGLE must be less than LIDAR_MAX_ANGLE")
    if setting.LIDAR_ANGLE_SIGN not in (-1, 1):
        raise ValueError("LIDAR_ANGLE_SIGN must be -1 or 1")


def normalize_points(raw_points):
    """SDKのrad座標を「前0度・右+90度」に変換する。"""
    return [
        ((setting.LIDAR_ANGLE_SIGN * (math.degrees(angle) - setting.LIDAR_FRONT_ANGLE) + 180) % 360 - 180, distance)
        for angle, distance in raw_points
        if math.isfinite(angle) and math.isfinite(distance)
        and setting.LIDAR_MIN_RANGE <= distance <= setting.LIDAR_MAX_RANGE
    ]


def _scan_process(connection, stopped, options):
    """SDKがGILを保持して待機しても、親の入力・制御を止めない。"""
    laser = None
    try:
        # spawn先にもCLIによる設定変更を明示的に渡す。
        for name, value in options.items():
            setattr(setting, name, value)
        import ydlidar

        ydlidar.os_init()
        laser = ydlidar.CYdLidar()
        configure_lidar(laser, ydlidar)
        if not laser.initialize() or not laser.turnOn():
            raise RuntimeError("LIDAR initialization/start failed")
        scan = ydlidar.LaserScan()
        stamp = None
        while not stopped.is_set():
            started = time.monotonic()
            if laser.doProcessSimple(scan):
                points = [(point.angle, point.range) for point in scan.points]
                stamp = started
                connection.send((points, stamp, None))
            else:
                # 最終成功時刻を更新せず、欠測指令を即時通知する。
                connection.send(([], stamp, None))
                stopped.wait(0.02)
    except Exception as error:
        connection.send(([], None, str(error) or type(error).__name__))
    finally:
        try:
            if laser is not None:
                try:
                    laser.turnOff()
                finally:
                    laser.disconnecting()
        finally:
            connection.close()


class Scanner:
    """SDK専用プロセスと受信スレッド。制御側には最新スキャンだけ公開。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.points, self.timestamp, self.error = [], None, None
        self.thread = threading.Thread(target=self.run, daemon=True, name="ad-lidar")

    def snapshot(self):
        with self.lock:
            return self.points, self.timestamp, self.error

    def run(self):
        context = multiprocessing.get_context("spawn")
        receiver, sender = context.Pipe(duplex=False)
        stopped = context.Event()
        options = {name: getattr(setting, name) for name in dir(setting)
                   if name.startswith("LIDAR_")}
        process = context.Process(target=_scan_process, args=(sender, stopped, options),
                                  daemon=True, name="ad-lidar-sdk")
        try:
            process.start()
            sender.close()
            while not self.stop_event.is_set():
                if receiver.poll(0.02):
                    points, stamp, error = receiver.recv()
                    with self.lock:
                        self.points, self.timestamp, self.error = points, stamp, error
                    if error:
                        break
                elif not process.is_alive():
                    raise RuntimeError(f"LIDAR process exited ({process.exitcode})")
        except Exception as error:
            with self.lock:
                self.error = str(error) or type(error).__name__
        finally:
            stopped.set()
            if process.pid is not None:
                process.join(timeout=0.5)
                if process.is_alive():
                    process.terminate()
                    process.join(timeout=0.2)
                if process.is_alive():
                    process.kill()
                    process.join(timeout=0.2)
                process.close()
            receiver.close()
            sender.close()

    def close(self):
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=1.5)


class ModecarMini:
    """SendCommand(steering, throttle)で両方とも-1〜1を受け取る車両。"""

    def __init__(self, *, test=False):
        validate_vehicle_settings()
        self.test = test
        self.settings = setting
        self.pwm = None
        self.scanner = Scanner()
        self.steering = self.throttle = 0.0
        self.closed = False
        if not test:
            import Adafruit_PCA9685

            self.pwm = Adafruit_PCA9685.PCA9685(
                address=setting.PWM_ADDRESS, busnum=setting.I2C_BUS)
            try:
                self.pwm.set_pwm_freq(setting.PWM_FREQUENCY)
                self.Stop()
            except BaseException:
                self.Stop()
                raise

    def SendCommand(self, steering: float, throttle: float) -> tuple[int, int]:
        """負=左/後退側、正=右/前進。範囲外・非有限値は受け付けない。

        戻り値は(ステアPWM, スロットルPWM)。test=Trueでは計算のみ。
        """
        if self.closed:
            raise RuntimeError("ModecarMini is closed")
        if not all(math.isfinite(value) and -1 <= value <= 1
                   for value in (steering, throttle)):
            raise ValueError("steering and throttle must be finite values in [-1, 1]")
        steering_value = steering_pwm(steering * 100)
        throttle_value = throttle_pwm(throttle * 100)
        if self.pwm is not None:
            try:
                if throttle == 0:
                    self.pwm.set_pwm(setting.CHANNEL_THROTTLE, 0, throttle_value)
                    self.pwm.set_pwm(setting.CHANNEL_STEERING, 0, steering_value)
                else:
                    self.pwm.set_pwm(setting.CHANNEL_STEERING, 0, steering_value)
                    self.pwm.set_pwm(setting.CHANNEL_THROTTLE, 0, throttle_value)
            except BaseException:
                self.Stop()
                raise
        self.steering, self.throttle = steering, throttle
        return steering_value, throttle_value

    def Stop(self):
        """駆動停止を先に送り、ステアを中央に戻す。"""
        self.steering = self.throttle = 0.0
        if self.pwm is not None:
            try:
                self.pwm.set_pwm(setting.CHANNEL_THROTTLE, 0, setting.THROTTLE_STOPPED_PWM)
            finally:
                self.pwm.set_pwm(setting.CHANNEL_STEERING, 0, setting.STEERING_CENTER_PWM)

    def start_lidar(self):
        if self.closed:
            raise RuntimeError("ModecarMini is closed")
        self.scanner.thread.start()

    def lidar_snapshot(self):
        return self.scanner.snapshot()

    def close(self):
        if self.closed:
            return
        try:
            self.Stop()
        finally:
            self.closed = True
            self.scanner.close()

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()
