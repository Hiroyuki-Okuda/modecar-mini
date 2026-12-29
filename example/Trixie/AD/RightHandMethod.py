"""右壁との距離だけで操舵する、シンプルな壁沿い走行。"""

import math
import statistics


# 調整するパラメータはこの3つ。距離はLIDAR原点からのm。
WALL_DISTANCE = 0.30  # 右壁までの目標距離
STOP_DISTANCE = 0.15  # 前方がこの距離以下なら停止
WALL_GAIN = 330.0  # 従来110の3倍。距離誤差1mあたりの操舵量[%]

PARAMETERS = ("WALL_DISTANCE", "STOP_DISTANCE", "WALL_GAIN")


def validate_parameters():
    for name in PARAMETERS:
        value = globals()[name]
        if not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} must be finite and positive")


def decide(points):
    """前0度・右+90度の有効点群から(操舵%, 走行許可%, 状態)を返す。

    走行許可は100か0。実際の駆動量はAD_RightHandのFORWARD_SPEEDで決める。
    """
    # 前方±30度と右方向±15度で、停止判定と右壁の存在確認。
    front = [distance for angle, distance in points if abs(angle) <= 30]
    right = [distance for angle, distance in points if abs(angle - 90) <= 15]
    if len(front) < 3 or len(right) < 3:
        return 0, 0, "STOP: insufficient scan coverage"
    if min(front) <= STOP_DISTANCE:
        return 0, 0, "STOP: front too close"

    # 右斜め前45度±15度を横距離に換算し、真横に来る前に壁の変化へ反応。
    # 斜め前が欠測なら真横を使う。設定項目は増やさない。
    ahead = [distance * math.sin(math.radians(angle))
             for angle, distance in points if 30 < angle <= 60]
    wall_distance = statistics.median(ahead if len(ahead) >= 3 else right)
    # 右壁が遠い→右へ、近い→左へ。中央値で単発の外れ値を抑える。
    error = wall_distance - WALL_DISTANCE
    steering = max(-80.0, min(80.0, WALL_GAIN * error))
    return steering, 100.0, "FOLLOW RIGHT WALL"
