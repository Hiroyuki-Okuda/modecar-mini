#!/usr/bin/env python3
"""右壁との距離で操舵する壁沿い走行。距離はm、角度はdeg、操舵/駆動は%。"""

import argparse
import glob
import math
from pathlib import Path
import signal
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "PWM"))
sys.path.insert(0, str(ROOT / "UTIL"))
import setting
import RightHandMethod as right_hand
from ModecarMini import ModecarMini, normalize_points, validate_vehicle_settings
from joycon import Joycon, JOYSTICK_DEADZONE as PWM_JOYSTICK_DEADZONE
from command_output import CommandOutput

# 車体・LIDAR・PWMの設定はPWM/setting.pyを参照する。

# --- 自動走行の前進速度 ---
FORWARD_SPEED = 0.90  # 0〜1の駆動指令割合。0=停止、1=前進最大（実速度ではない）

# --- 制御周期・データ監視 [秒 / Hz] ---
CONTROL_HZ = 20.0  # 処理時間込みで50ms周期を目標にする
SCAN_TIMEOUT = 0.50  # LIDARデータの鮮度上限[秒]
STARTUP_TIMEOUT = 5.0  # LIDAR初回データの待機上限[秒]
COMMAND_TIMEOUT = 0.25  # 制御側の指令更新が途絶えたらPWMスレッドが停止[秒]

# --- UI・ジョイスティック操作 ---
ECHO_INTERVAL = 0.2  # 別スレッドによる状態の画面出力間隔[秒]
JOYSTICK_DEADZONE = PWM_JOYSTICK_DEADZONE  # PWM側と同じ初期値0.1
JOYSTICK_BUTTON = 0  # 押下中のみ自動駆動を許可（Linux番号、0始まり）
JOYSTICK_X_AXIS = 0  # アナログ1: ステアリング
JOYSTICK_Y_AXIS = 4  # アナログ4: スロットル（負入力で前進）

# CLIでも同じグローバル値を起動時に上書きできる。
CONTROL_PARAMETERS = ("CONTROL_HZ", "SCAN_TIMEOUT", "STARTUP_TIMEOUT",
                      "COMMAND_TIMEOUT", "JOYSTICK_DEADZONE")
SPEED_PARAMETERS = ("FORWARD_SPEED",)


def validate_parameters():
    if not math.isfinite(FORWARD_SPEED) or not 0 <= FORWARD_SPEED <= 1:
        raise ValueError("FORWARD_SPEED must be finite and in [0, 1]")
    for name in CONTROL_PARAMETERS + ("ECHO_INTERVAL",):
        value = globals()[name]
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")
    if JOYSTICK_DEADZONE >= 1:
        raise ValueError("JOYSTICK_DEADZONE must be less than 1")
    if COMMAND_TIMEOUT <= 1.0 / CONTROL_HZ:
        raise ValueError("COMMAND_TIMEOUT must exceed the control period")
    if min(JOYSTICK_BUTTON, JOYSTICK_X_AXIS, JOYSTICK_Y_AXIS) < 0:
        raise ValueError("joystick button/axis numbers must be nonnegative")
    if JOYSTICK_X_AXIS == JOYSTICK_Y_AXIS:
        raise ValueError("joystick X/Y axis numbers must differ")


class StatusDisplay:
    """最新状態だけを保持し、端末出力の待ちを制御スレッドから分離する。"""

    def __init__(self):
        self.lock = threading.Lock()
        self.latest = None
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self.run, daemon=True, name="ad-display")

    def update(self, state, steering, throttle, cycle_ms, work_ms, diagnostics=""):
        with self.lock:
            self.latest = (state, steering, throttle, cycle_ms, work_ms, diagnostics)

    def run(self):
        while not self.stop_event.is_set():
            with self.lock:
                latest = self.latest
            # ロックを解放してからprintする。遅い出力でもupdateを待たせない。
            if latest is not None:
                state, steering, throttle, cycle_ms, work_ms, diagnostics = latest
                try:
                    print(f"{state}: steering={steering:+.1f}% throttle={throttle:.1f}%"
                          f" cycle={cycle_ms:.1f}ms work={work_ms:.1f}ms {diagnostics}", flush=True)
                except (OSError, ValueError):
                    return
            self.stop_event.wait(ECHO_INTERVAL)

    def close(self):
        self.stop_event.set()
        if self.thread.is_alive():
            self.thread.join(timeout=0.3)


class ControlRate:
    """処理時間を差し引いて次の期限まで待ち、超過時は過去の周期を飛ばす。"""

    def __init__(self, hz):
        self.period = 1.0 / hz
        self.deadline = time.monotonic()
        self.missed = 0

    def wait(self, stopped):
        self.deadline += self.period
        now = time.monotonic()
        if self.deadline < now:
            missed = math.floor((now - self.deadline) / self.period) + 1
            self.missed += missed
            self.deadline += missed * self.period
        stopped.wait(max(0.0, self.deadline - now))


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--test", action="store_true", help="LIDAR・ジョイコンを読みPWMは出力しない")
    vehicle_options = {
        "port": "LIDAR_PORT", "front_angle": "LIDAR_FRONT_ANGLE",
        "angle_sign": "LIDAR_ANGLE_SIGN",
    }
    for option, name in vehicle_options.items():
        value = getattr(setting, name)
        parser.add_argument("--" + option.replace("_", "-"), type=type(value), default=value)
    for name in CONTROL_PARAMETERS + SPEED_PARAMETERS + ("JOYSTICK_BUTTON", "JOYSTICK_X_AXIS", "JOYSTICK_Y_AXIS"):
        value = globals()[name]
        help_text = "自動前進の駆動指令割合（0〜1、0=停止、1=前進最大）" if name == "FORWARD_SPEED" else None
        parser.add_argument("--" + name.lower().replace("_", "-"), type=type(value), default=value,
                            help=help_text)
    for name in right_hand.PARAMETERS:
        value = getattr(right_hand, name)
        parser.add_argument("--" + name.lower().replace("_", "-"), type=type(value), default=value)
    args = parser.parse_args()
    # スレッド起動前に一度だけ適用する。制御中は設定を変更しない。
    for name in CONTROL_PARAMETERS + SPEED_PARAMETERS + ("JOYSTICK_BUTTON", "JOYSTICK_X_AXIS", "JOYSTICK_Y_AXIS"):
        globals()[name] = getattr(args, name.lower())
    for name in right_hand.PARAMETERS:
        setattr(right_hand, name, getattr(args, name.lower()))
    for option, name in vehicle_options.items():
        setattr(setting, name, getattr(args, option))
    try:
        validate_vehicle_settings()
        validate_parameters()
        right_hand.validate_parameters()
    except ValueError as error:
        parser.error(str(error))
    return args


def main():
    args = arguments()
    vehicle = None

    stopped = threading.Event()
    old_handlers = {}
    display = StatusDisplay()
    joycon = None
    output = None
    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            old_handlers[sig] = signal.signal(sig, lambda *_: stopped.set())
        vehicle = ModecarMini(test=args.test)
        joystick_paths = sorted(glob.glob("/dev/input/js*"))
        if joystick_paths:
            joycon = Joycon(joystick_paths[0], JOYSTICK_BUTTON, JOYSTICK_X_AXIS, JOYSTICK_Y_AXIS)
            joycon.start()
            print(f"ジョイコン: {joystick_paths[0]} / ボタン{JOYSTICK_BUTTON}押下中のみ自動駆動有効")
        else:
            print("ジョイコン未接続: 自動運転のみで走行します。")
        vehicle.start_lidar()
        started = time.monotonic()
        print("右壁沿い自動走行開始 / Ctrl+Cで停止" + (" (TEST: PWM出力なし)" if args.test else ""))
        output = CommandOutput(vehicle, timeout=COMMAND_TIMEOUT)
        output.thread.start()
        display.thread.start()
        rate = ControlRate(CONTROL_HZ)
        previous_cycle = None
        cached_raw = cached_stamp = None
        decision = (0, 0, "WAIT: LIDAR")
        while not stopped.is_set():
            now = time.monotonic()
            cycle_ms = 0.0 if previous_cycle is None else (now - previous_cycle) * 1000
            previous_cycle = now
            pwm_ms, pwm_delay_ms, pwm_age_ms = output.snapshot()
            raw, stamp, error = vehicle.lidar_snapshot()
            if error:
                raise RuntimeError(f"LIDAR: {error}")
            if stamp is None:
                steering, throttle, state = 0, 0, "WAIT: LIDAR"
                if now - started > STARTUP_TIMEOUT:
                    raise RuntimeError("LIDAR startup timeout")
            elif now - stamp > SCAN_TIMEOUT:
                raise RuntimeError("LIDAR scan timeout")
            else:
                # LIDARは10Hz、制御は20Hz。同じ点群を再計算しない。
                # 読み取り失敗では時刻が同じでも空点群へ更新される。
                if raw is not cached_raw or stamp != cached_stamp:
                    decision = right_hand.decide(normalize_points(raw))
                    cached_raw, cached_stamp = raw, stamp
                steering, throttle, state = decision
                # 走行許可100/停止0に、指定した前進速度を適用する。
                throttle *= FORWARD_SPEED
            joy_age = "-"
            if joycon is not None:
                joystick = joycon.snapshot()
                if joystick.error:
                    raise RuntimeError(joystick.error)
                # LIDAR初期化待ちの間は手動入力でも駆動しない。
                steering, throttle = joystick.override(steering, throttle, JOYSTICK_DEADZONE)
                if stamp is None:
                    throttle = 0
                state += f" / AUTO DRIVE {'ON' if joystick.enabled else 'OFF'}"
                if joystick.received_at is not None:
                    joy_age = f"{(time.monotonic() - joystick.received_at) * 1000:.1f}"
            if stopped.is_set():
                break
            output.submit(steering / 100.0, throttle / 100.0)
            work_ms = (time.monotonic() - now) * 1000
            scan_age = "-" if stamp is None else f"{(now - stamp) * 1000:.1f}"
            display.update(state, steering, throttle, cycle_ms, work_ms,
                           f"scan_age={scan_age}ms joy_age={joy_age}ms"
                           f" pwm={pwm_ms:.1f}ms pwm_delay={pwm_delay_ms:.1f}ms"
                           f" pwm_age={pwm_age_ms:.1f}ms missed={rate.missed}")
            rate.wait(stopped)
    finally:
        try:
            try:
                if output is not None:
                    output.close()
            finally:
                if vehicle is not None:
                    vehicle.close()
        finally:
            try:
                if joycon is not None:
                    joycon.close()
            finally:
                display.close()
                for sig, handler in old_handlers.items():
                    signal.signal(sig, handler)
                print("停止しました。")


if __name__ == "__main__":
    main()
