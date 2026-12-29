# PCA9685 I2C address / PCA9685のI2Cアドレス
PWM_ADDRESS = 0x40
# PWM output frequency in hertz / PWM出力周波数（Hz）
PWM_FREQUENCY = 60
# I2C bus number used to access the board / 基板にアクセスするI2Cバス番号
I2C_BUS = 1

# PCA9685 channel connected to steering / ステアに接続されたPCA9685チャンネル
CHANNEL_STEERING = 0
# PCA9685 channel connected to throttle / スロットルに接続されたPCA9685チャンネル
CHANNEL_THROTTLE = 1

# Steering center PWM count / ステア中央のPWMカウント値
STEERING_CENTER_PWM = 410
# 実機確認: PWMを小さくすると右、大きくすると左へ操舵する。
# Steering PWM count at full right / ステアを右いっぱいにしたときのPWMカウント値
STEERING_RIGHT_PWM = 310
# Steering PWM count at full left / ステアを左いっぱいにしたときのPWMカウント値
STEERING_LEFT_PWM = 510
# Minimum allowed steering PWM count / ステアPWMカウント値の下限
STEERING_PWM_MIN = 250
# Maximum allowed steering PWM count / ステアPWMカウント値の上限
STEERING_PWM_MAX = 550

# Throttle PWM count at stop / スロットル停止時のPWMカウント値
THROTTLE_STOPPED_PWM = 410
# Throttle PWM count at full forward / 前進最大時のPWMカウント値
THROTTLE_FORWARD_PWM = 500
# Throttle PWM count at full reverse / 後退最大時のPWMカウント値
THROTTLE_REVERSE_PWM = 250


# MOTOR JOGGING : motor_jog.py
# Step size for jogging the motor / モータをジョグ運転する際のステップサイズ
JOG_STEP = 10


# ModecarMini: vehicle / LIDAR settings
# 車幅方向の障害物検査範囲（LIDAR中心から車体半幅＋余裕）[m]
VEHICLE_CORRIDOR_HALF_WIDTH = 0.50
# SDK角度上での車体正面[deg]と右方向の符号
LIDAR_FRONT_ANGLE = 0.0
LIDAR_ANGLE_SIGN = 1
LIDAR_PORT = "/dev/serial0"
LIDAR_BAUDRATE = 230400
LIDAR_SCAN_FREQUENCY = 10.0
LIDAR_SAMPLE_RATE = 4
LIDAR_SINGLE_CHANNEL = False
LIDAR_MAX_ANGLE = 180.0
LIDAR_MIN_ANGLE = -180.0
LIDAR_MAX_RANGE = 16.0
LIDAR_MIN_RANGE = 0.02
LIDAR_INTENSITY = True
