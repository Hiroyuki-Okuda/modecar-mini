import os
import select
import sys
import termios
import tty

import Adafruit_PCA9685
import setting
from motor_interactive import steering_pwm, throttle_pwm



def print_status(steering_value: int, throttle_value: int) -> None:
    sys.stdout.write(
        f"Q:EXIT N:NEUTRAL STR:{steering_value} THR:{throttle_value}\r\n"
    )
    sys.stdout.flush()


def main() -> None:
    if not sys.stdin.isatty():
        raise RuntimeError("このプログラムはキーボード入力可能な端末で実行してください。")

    pwm = Adafruit_PCA9685.PCA9685(
        address=setting.PWM_ADDRESS,
        busnum=setting.I2C_BUS,
    )
    pwm.set_pwm_freq(setting.PWM_FREQUENCY)

    fd = sys.stdin.fileno()
    terminal_settings = termios.tcgetattr(fd)
    steering_duty = 0
    throttle_duty = 0

    try:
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
        print_status(
            steering_pwm(steering_duty),
            throttle_pwm(throttle_duty),
        )
        tty.setraw(fd)

        running = True
        while running:
            ready, _, _ = select.select([sys.stdin], [], [])
            if not ready:
                continue

            key = os.read(fd, 1).decode("utf-8", errors="ignore").lower()
            if key in ("q", "\x1b", "\x03"):
                running = False
            elif key == "w":
                throttle_duty = min(100, throttle_duty + setting.JOG_STEP)
            elif key == "s":
                throttle_duty = max(-100, throttle_duty - setting.JOG_STEP)
            elif key == "a":
                steering_duty = min(100, steering_duty + setting.JOG_STEP)
            elif key == "d":
                steering_duty = max(-100, steering_duty - setting.JOG_STEP)
            elif key in ("n", " "):
                steering_duty = 0
                throttle_duty = 0
            else:
                continue

            steering_value = steering_pwm(steering_duty)
            throttle_value = throttle_pwm(throttle_duty)
            if running:
                pwm.set_pwm(setting.CHANNEL_STEERING, 0, steering_value)
                pwm.set_pwm(setting.CHANNEL_THROTTLE, 0, throttle_value)

            print_status(steering_value, throttle_value)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, terminal_settings)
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
        print("\n終了しました。")


if __name__ == "__main__":
    main()
