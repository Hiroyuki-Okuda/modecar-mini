"""実機に接続せず、車両API・PWM設定・停止処理を検証する。"""

import math
import sys
import types
import unittest
from unittest.mock import Mock, patch

import ModecarMini as modecar


class VehicleTests(unittest.TestCase):
    def test_normalized_commands_use_pwm_settings(self):
        s = modecar.setting
        with modecar.ModecarMini(test=True) as car:
            self.assertEqual(car.SendCommand(0, 0),
                             (s.STEERING_CENTER_PWM, s.THROTTLE_STOPPED_PWM))
            self.assertEqual(car.SendCommand(1, 1),
                             (s.STEERING_RIGHT_PWM, s.THROTTLE_FORWARD_PWM))
            self.assertEqual(car.SendCommand(-1, -1),
                             (s.STEERING_LEFT_PWM, s.THROTTLE_REVERSE_PWM))
            self.assertEqual(car.SendCommand(0.5, -0.5),
                             (int((s.STEERING_CENTER_PWM + s.STEERING_RIGHT_PWM) / 2),
                              int((s.THROTTLE_STOPPED_PWM + s.THROTTLE_REVERSE_PWM) / 2)))

    def test_pwm_calibration_is_read_from_setting(self):
        with patch.object(modecar.setting, "THROTTLE_FORWARD_PWM", 480), \
                modecar.ModecarMini(test=True) as car:
            self.assertEqual(car.SendCommand(0, 1)[1], 480)

    def test_invalid_commands_are_rejected(self):
        with modecar.ModecarMini(test=True) as car:
            for steering, throttle in ((1.1, 0), (0, -1.1), (math.nan, 0), (0, math.inf)):
                with self.subTest(steering=steering, throttle=throttle):
                    with self.assertRaises(ValueError):
                        car.SendCommand(steering, throttle)

    def test_test_mode_never_initializes_hardware(self):
        board = Mock()
        with patch.dict(sys.modules, {"Adafruit_PCA9685": board, "ydlidar": Mock()}):
            with modecar.ModecarMini(test=True) as car:
                car.SendCommand(1, 1)
                self.assertFalse(car.scanner.thread.is_alive())
        board.PCA9685.assert_not_called()

    def test_pwm_stop_order_and_close(self):
        pwm = Mock()
        sdk = types.SimpleNamespace(PCA9685=Mock(return_value=pwm))
        s = modecar.setting
        with patch.dict(sys.modules, {"Adafruit_PCA9685": sdk}):
            car = modecar.ModecarMini()
            car.SendCommand(1, 0)
            self.assertEqual(pwm.set_pwm.call_args_list[-2].args,
                             (s.CHANNEL_THROTTLE, 0, s.THROTTLE_STOPPED_PWM))
            self.assertEqual(pwm.set_pwm.call_args_list[-1].args,
                             (s.CHANNEL_STEERING, 0, s.STEERING_RIGHT_PWM))
            car.close()
        self.assertEqual(pwm.set_pwm.call_args_list[-2].args,
                         (s.CHANNEL_THROTTLE, 0, s.THROTTLE_STOPPED_PWM))
        self.assertEqual(pwm.set_pwm.call_args_list[-1].args,
                         (s.CHANNEL_STEERING, 0, s.STEERING_CENTER_PWM))
        self.assertTrue(car.scanner.stop_event.is_set())
        with self.assertRaises(RuntimeError):
            car.SendCommand(0, 1)

    def test_send_error_attempts_neutral(self):
        pwm = Mock()
        sdk = types.SimpleNamespace(PCA9685=Mock(return_value=pwm))
        with patch.dict(sys.modules, {"Adafruit_PCA9685": sdk}):
            car = modecar.ModecarMini()
            pwm.set_pwm.side_effect = [OSError("I2C failed"), None, None]
            with self.assertRaisesRegex(OSError, "I2C failed"):
                car.SendCommand(1, 1)
            self.assertEqual(pwm.set_pwm.call_args_list[-2].args[2],
                             modecar.setting.THROTTLE_STOPPED_PWM)
            self.assertEqual(pwm.set_pwm.call_args_list[-1].args[2],
                             modecar.setting.STEERING_CENTER_PWM)
            pwm.set_pwm.side_effect = None
            car.close()

    def test_vehicle_parameters_reject_invalid_mounting_and_range(self):
        for overrides in ({"LIDAR_ANGLE_SIGN": 0}, {"LIDAR_FRONT_ANGLE": math.nan},
                          {"VEHICLE_CORRIDOR_HALF_WIDTH": 0}, {"LIDAR_MIN_RANGE": 20}):
            with patch.multiple(modecar.setting, **overrides):
                with self.assertRaises(ValueError):
                    modecar.validate_vehicle_settings()

    def test_lidar_configuration_uses_vehicle_parameters(self):
        sdk = Mock()
        laser = Mock()
        with patch.multiple(modecar.setting, LIDAR_PORT="/dev/test-lidar",
                            LIDAR_BAUDRATE=115200, LIDAR_MAX_RANGE=8.0,
                            LIDAR_SCAN_FREQUENCY=8.0):
            modecar.configure_lidar(laser, sdk)
        values = {call.args[0]: call.args[1] for call in laser.setlidaropt.call_args_list}
        self.assertEqual(values[sdk.LidarPropSerialPort], "/dev/test-lidar")
        self.assertEqual(values[sdk.LidarPropSerialBaudrate], 115200)
        self.assertEqual(values[sdk.LidarPropMaxRange], 8.0)
        self.assertEqual(values[sdk.LidarPropScanFrequency], 8.0)


if __name__ == "__main__":
    unittest.main()
