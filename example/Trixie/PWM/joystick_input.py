"""ハードウェア初期化を伴わないジョイスティック入力の共通変換。"""

JOYSTICK_DEADZONE = 0.1


def axis_to_duty(value: int, invert: bool = False,
                 deadzone: float = JOYSTICK_DEADZONE) -> int:
    normalized = max(-1.0, min(1.0, value / 32767))
    if invert:
        normalized = -normalized

    magnitude = abs(normalized)
    if magnitude <= deadzone:
        return 0

    scaled = (magnitude - deadzone) / (1 - deadzone)
    return round((1 if normalized > 0 else -1) * scaled * 100)
