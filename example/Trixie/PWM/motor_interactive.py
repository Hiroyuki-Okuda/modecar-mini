import setting




def steering_pwm(duty: int) -> int:
    if duty >= 0:
        pwm = setting.STEERING_CENTER_PWM + (
            (setting.STEERING_RIGHT_PWM - setting.STEERING_CENTER_PWM) * duty / 100
        )
    else:
        pwm = setting.STEERING_CENTER_PWM + (
            (setting.STEERING_LEFT_PWM - setting.STEERING_CENTER_PWM) * abs(duty) / 100
        )
    return max(
        setting.STEERING_PWM_MIN,
        min(setting.STEERING_PWM_MAX, int(pwm)),
    )


def throttle_pwm(duty: int) -> int:
    if duty >= 0:
        return int(
            setting.THROTTLE_STOPPED_PWM
            + (setting.THROTTLE_FORWARD_PWM - setting.THROTTLE_STOPPED_PWM)
            * duty
            / 100
        )
    return int(
        setting.THROTTLE_STOPPED_PWM
        + (setting.THROTTLE_REVERSE_PWM - setting.THROTTLE_STOPPED_PWM)
        * abs(duty)
        / 100
    )


def read_duty(prompt: str) -> int | None:
    while True:
        value = input(prompt).strip()
        if value.lower() == "q":
            return None

        try:
            duty = int(value)
        except ValueError:
            print("整数で入力してください。")
            continue

        if not -100 <= duty <= 100:
            print("-100 から 100 の範囲で入力してください。")
            continue
        return duty


def main() -> None:
    import Adafruit_PCA9685

    pwm = Adafruit_PCA9685.PCA9685(
        address=setting.PWM_ADDRESS,
        busnum=setting.I2C_BUS,
    )
    pwm.set_pwm_freq(setting.PWM_FREQUENCY)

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

        print("ステア／モーター PWM テスト (終了: q)")
        print("デューティー比は -100〜100。最初は小さい値で試してください。")

        while True:
            steer = read_duty("ステア (-100:左, 0:中央, 100:右): ")
            if steer is None:
                break

            throttle = read_duty("モーター (-100:逆転, 0:停止, 100:前進): ")
            if throttle is None:
                break

            steering_value = steering_pwm(steer)
            throttle_value = throttle_pwm(throttle)
            print(
                f"ステア：{steer}（PWM生値：{steering_value}）"
                f"　モーター：{throttle_value}　で駆動します",
                flush=True,
            )
            pwm.set_pwm(setting.CHANNEL_STEERING, 0, steering_value)
            pwm.set_pwm(setting.CHANNEL_THROTTLE, 0, throttle_value)
    finally:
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
        print("\n停止しました。")


if __name__ == "__main__":
    main()
