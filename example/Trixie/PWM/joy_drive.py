import glob
import os
import select
import struct
import sys
import termios
import tty

import Adafruit_PCA9685
import setting
from motor_interactive import steering_pwm, throttle_pwm
from joystick_input import JOYSTICK_DEADZONE, axis_to_duty


POLL_INTERVAL = 0.1
JOYSTICK_EVENT = struct.Struct("IhBB")
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80
JOYSTICK_X_AXIS = 0
JOYSTICK_Y_AXIS = 1


def print_status(steering_value: int, throttle_value: int) -> None:
    sys.stdout.write(
        f"Q:EXIT N:NEUTRAL STR:{steering_value} THR:{throttle_value}\r\n"
    )
    sys.stdout.flush()


def main() -> None:
    if not sys.stdin.isatty():
        raise RuntimeError("このプログラムはキーボード入力可能な端末で実行してください。")

    joystick_paths = sorted(glob.glob("/dev/input/js*"))
    joystick_fd = None
    if not joystick_paths:
        print("ジョイスティックが見つかりません。キーボードのみで実行します。")

    pwm = Adafruit_PCA9685.PCA9685(
        address=setting.PWM_ADDRESS,
        busnum=setting.I2C_BUS,
    )
    pwm.set_pwm_freq(setting.PWM_FREQUENCY)

    fd = sys.stdin.fileno()
    terminal_settings = termios.tcgetattr(fd)
    terminal_raw = False
    steering_duty = 0
    throttle_duty = 0
    x_axis = 0
    y_axis = 0
    joystick_steering_active = False
    joystick_throttle_active = False
    event_buffer = bytearray()
    last_pwm_values = None

    try:
        if joystick_paths:
            joystick_fd = os.open(
                joystick_paths[0],
                os.O_RDONLY | os.O_NONBLOCK,
            )
            print(f"ジョイスティック: {joystick_paths[0]}")

        pwm.set_pwm(
            setting.CHANNEL_STEERING,
            0,
            setting.STEERING_CENTER_PWM,
        )
        pwm.set_pwm(
            setting.CHANNEL_THROTTLE,
            0,
            setting.THROTTLE_STOPPED_PWM,
        )
        print("W/S: throttle  A/D: steering  N/SPACE: neutral  Q/ESC: exit")
        tty.setraw(fd)
        terminal_raw = True

        running = True
        while running:
            watched_fds = [sys.stdin]
            if joystick_fd is not None:
                watched_fds.append(joystick_fd)
            readable, _, _ = select.select(
                watched_fds,
                [],
                [],
                POLL_INTERVAL,
            )

            if sys.stdin in readable:
                key = os.read(fd, 1).decode("utf-8", errors="ignore").lower()
                if key in ("q", "\x1b", "\x03"):
                    running = False
                elif key == "w":
                    throttle_duty = min(100, throttle_duty + setting.JOG_STEP)
                    joystick_throttle_active = False
                elif key == "s":
                    throttle_duty = max(-100, throttle_duty - setting.JOG_STEP)
                    joystick_throttle_active = False
                elif key == "a":
                    steering_duty = min(100, steering_duty + setting.JOG_STEP)
                    joystick_steering_active = False
                elif key == "d":
                    steering_duty = max(-100, steering_duty - setting.JOG_STEP)
                    joystick_steering_active = False
                elif key in ("n", " "):
                    steering_duty = 0
                    throttle_duty = 0
                    joystick_steering_active = False
                    joystick_throttle_active = False

            if joystick_fd is not None and joystick_fd in readable:
                try:
                    event_buffer.extend(
                        os.read(joystick_fd, JOYSTICK_EVENT.size * 32)
                    )
                except OSError as error:
                    print(f"\nジョイスティックを読み取れません: {error}")
                    os.close(joystick_fd)
                    joystick_fd = None
                else:
                    while len(event_buffer) >= JOYSTICK_EVENT.size:
                        _, value, event_type, number = JOYSTICK_EVENT.unpack_from(
                            event_buffer
                        )
                        del event_buffer[:JOYSTICK_EVENT.size]
                        if event_type & ~JS_EVENT_INIT != JS_EVENT_AXIS:
                            continue

                        if number == JOYSTICK_X_AXIS:
                            x_axis = value
                            if abs(value / 32767) > JOYSTICK_DEADZONE:
                                steering_duty = axis_to_duty(value)
                                joystick_steering_active = True
                            elif joystick_steering_active:
                                steering_duty = 0
                                joystick_steering_active = False
                        elif number == JOYSTICK_Y_AXIS:
                            y_axis = value
                            if abs(value / 32767) > JOYSTICK_DEADZONE:
                                throttle_duty = axis_to_duty(value, invert=True)
                                joystick_throttle_active = True
                            elif joystick_throttle_active:
                                throttle_duty = 0
                                joystick_throttle_active = False

            if joystick_steering_active:
                steering_duty = axis_to_duty(x_axis)
            if joystick_throttle_active:
                throttle_duty = axis_to_duty(y_axis, invert=True)

            steering_value = steering_pwm(steering_duty)
            throttle_value = throttle_pwm(throttle_duty)
            pwm_values = (steering_value, throttle_value)
            if pwm_values != last_pwm_values:
                pwm.set_pwm(setting.CHANNEL_STEERING, 0, steering_value)
                pwm.set_pwm(setting.CHANNEL_THROTTLE, 0, throttle_value)
                last_pwm_values = pwm_values

            print_status(steering_value, throttle_value)
    finally:
        try:
            pwm.set_pwm(
                setting.CHANNEL_THROTTLE,
                0,
                setting.THROTTLE_STOPPED_PWM,
            )
            pwm.set_pwm(
                setting.CHANNEL_STEERING,
                0,
                setting.STEERING_CENTER_PWM,
            )
        finally:
            if terminal_raw:
                termios.tcsetattr(fd, termios.TCSADRAIN, terminal_settings)
            if joystick_fd is not None:
                os.close(joystick_fd)
            print("\n終了しました。")


if __name__ == "__main__":
    main()
