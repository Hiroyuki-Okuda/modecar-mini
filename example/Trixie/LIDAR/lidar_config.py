"""T-mini Plus connection settings shared by the viewer and autonomous driving."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "PWM"))
import setting


PORT = setting.LIDAR_PORT
MAX_RANGE = setting.LIDAR_MAX_RANGE
MIN_RANGE = setting.LIDAR_MIN_RANGE


def configure_lidar(laser, sdk, port=None, max_range=None):
    options = (
        (sdk.LidarPropSerialPort, setting.LIDAR_PORT if port is None else port),
        (sdk.LidarPropSerialBaudrate, setting.LIDAR_BAUDRATE),
        (sdk.LidarPropLidarType, sdk.TYPE_TRIANGLE),
        (sdk.LidarPropDeviceType, sdk.YDLIDAR_TYPE_SERIAL),
        (sdk.LidarPropScanFrequency, setting.LIDAR_SCAN_FREQUENCY),
        (sdk.LidarPropSampleRate, setting.LIDAR_SAMPLE_RATE),
        (sdk.LidarPropSingleChannel, setting.LIDAR_SINGLE_CHANNEL),
        (sdk.LidarPropMaxAngle, setting.LIDAR_MAX_ANGLE),
        (sdk.LidarPropMinAngle, setting.LIDAR_MIN_ANGLE),
        (sdk.LidarPropMaxRange, setting.LIDAR_MAX_RANGE if max_range is None else max_range),
        (sdk.LidarPropMinRange, setting.LIDAR_MIN_RANGE),
        (sdk.LidarPropIntenstiy, setting.LIDAR_INTENSITY),
    )
    for option, value in options:
        if laser.setlidaropt(option, value) is False:
            raise RuntimeError(f"Failed to set LIDAR option {option}.")
