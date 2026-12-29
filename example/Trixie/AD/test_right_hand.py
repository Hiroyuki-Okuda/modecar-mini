"""実機を動かさず、合成点群と偽PWMで制御・停止を検証する。"""

import math
import sys
import threading
import types
import unittest
from unittest.mock import Mock, patch

import AD_RightHand as ad
import RightHandMethod as right_hand
import joycon as joycon_module
import ModecarMini as modecar


def scan(front=2.0, right=0.45, right_front=None, left_front=2.0, left=0.45):
    if right_front is None:
        right_front = right * math.sqrt(2)
    return [(center + delta, distance)
            for center, distance in ((0, front), (45, right_front), (90, right),
                                     (-45, left_front), (-90, left))
            for delta in (-1, 0, 1)]


class ControllerTests(unittest.TestCase):
    def test_forward_speed_rejects_invalid_values_and_accepts_endpoints(self):
        for speed in (-0.01, 1.01, math.nan, math.inf):
            with self.subTest(speed=speed), patch.object(ad, "FORWARD_SPEED", speed):
                with self.assertRaisesRegex(ValueError, "FORWARD_SPEED"):
                    ad.validate_parameters()
        for speed in (0.0, 1.0):
            with patch.object(ad, "FORWARD_SPEED", speed):
                ad.validate_parameters()

    def test_cli_forward_speed_controls_auto_drive_and_preserves_stop(self):
        for speed, points, expected in (
                (0.0, scan(), 0.0), (0.4, scan(), 0.4), (1.0, scan(), 1.0),
                (0.4, scan(right=2, right_front=2), 0.4),
                (0.4, scan(front=right_hand.STOP_DISTANCE), 0.0)):
            with self.subTest(speed=speed, expected=expected):
                car = Mock()
                raw = [(math.radians(angle), distance) for angle, distance in points]
                car.lidar_snapshot.side_effect = [(raw, ad.time.monotonic(), None),
                                                 RuntimeError("end speed test")]
                with patch.object(ad, "FORWARD_SPEED", 0.25), \
                        patch.object(ad, "ModecarMini", return_value=car), \
                        patch.object(ad, "StatusDisplay"), \
                        patch.object(ad.glob, "glob", return_value=[]), \
                        patch.object(sys, "argv", ["AD_RightHand.py", "--test",
                                                   "--forward-speed", str(speed)]):
                    with self.assertRaisesRegex(RuntimeError, "end speed test"):
                        ad.main()
                    self.assertEqual(ad.FORWARD_SPEED, speed)
                self.assertAlmostEqual(car.SendCommand.call_args.args[1], expected)
                car.close.assert_called_once()

    def test_parallel_wall_and_distance_correction(self):
        steer, throttle, _ = right_hand.decide(scan())
        self.assertAlmostEqual(steer, 0)
        self.assertGreater(throttle, 0)
        self.assertGreater(right_hand.decide(scan(right=0.70))[0], 0)
        self.assertLess(right_hand.decide(scan(right=0.30))[0], 0)

    def test_only_front_and_right_measurements_are_required(self):
        points = [(a, d) for a, d in scan() if abs(a) <= 2 or abs(a - 90) <= 2]
        self.assertGreater(right_hand.decide(points)[1], 0)

    def test_front_obstacle_stops_even_when_right_is_open(self):
        for distance in (0.01, right_hand.STOP_DISTANCE):
            with self.subTest(distance=distance):
                self.assertEqual(right_hand.decide(scan(front=distance, right=2))[:2], (0, 0))
        self.assertGreater(right_hand.decide(scan(front=right_hand.STOP_DISTANCE + 0.01))[1], 0)
        self.assertEqual(right_hand.decide(scan() + [(25, 0.01)])[1], 0)

    def test_right_distance_median_ignores_one_outlier(self):
        steer, _, _ = right_hand.decide(scan() + [(90, 8.0)])
        self.assertAlmostEqual(steer, 0)

    def test_front_right_wall_change_is_detected_before_side_distance_changes(self):
        # 真横は目標距離のままでも、斜め前の壁への接近・離反で補正する。
        closer = scan(right=0.45, right_front=0.30 * math.sqrt(2))
        farther = scan(right=0.45, right_front=0.60 * math.sqrt(2))
        self.assertLess(right_hand.decide(closer)[0], 0)
        self.assertGreater(right_hand.decide(farther)[0], 0)

    def test_default_steering_response_is_three_times_previous_gain_before_limit(self):
        for distance in (0.35, 0.55):
            with self.subTest(distance=distance):
                points = scan(right=distance)
                current = right_hand.decide(points)[0]
                with patch.object(right_hand, "WALL_GAIN", 110.0):
                    previous = right_hand.decide(points)[0]
                self.assertAlmostEqual(current, previous * 3)

    def test_steering_is_limited_and_wall_gain_adjusts_correction(self):
        self.assertEqual(right_hand.decide(scan(right=10))[0], 80)
        with patch.object(right_hand, "WALL_GAIN", 10000):
            self.assertEqual(right_hand.decide(scan(right=0.02))[0], -80)
        with patch.object(right_hand, "WALL_GAIN", 50):
            gentle = right_hand.decide(scan(right=0.70))[0]
        with patch.object(right_hand, "WALL_GAIN", 100):
            strong = right_hand.decide(scan(right=0.70))[0]
        self.assertAlmostEqual(strong, gentle * 2)

    def test_missing_or_invalid_measurements_are_not_open_space(self):
        for points in ([], [(0, 2)], [(a, d) for a, d in scan() if a < 80]):
            self.assertEqual(right_hand.decide(points)[1], 0)
        self.assertEqual(ad.normalize_points([(0, 0), (0, math.nan), (math.inf, 1)]), [])

    def test_mounting_angle_and_direction(self):
        with patch.multiple(modecar.setting, LIDAR_FRONT_ANGLE=90, LIDAR_ANGLE_SIGN=-1):
            points = ad.normalize_points([(math.radians(45), 1)])
        self.assertEqual(points, [(45, 1)])

    def test_bad_parameters_rejected(self):
        for overrides in ({"stop_distance": 0}, {"scan_timeout": 0},
                          {"wall_distance": -1}, {"wall_gain": math.nan}):
            name, value = next(iter(overrides.items()))
            module = right_hand if name.upper() in right_hand.PARAMETERS else ad
            with patch.object(module, name.upper(), value):
                with self.assertRaises(ValueError):
                    module.validate_parameters()

    def test_cli_updates_shared_globals(self):
        with patch.multiple(right_hand, WALL_DISTANCE=0.45, WALL_GAIN=110.0), \
                patch.object(modecar.setting, "LIDAR_FRONT_ANGLE", 0.0), \
                patch.object(sys, "argv", ["AD_RightHand.py", "--test", "--wall-distance", "0.55",
                                          "--wall-gain", "80", "--front-angle", "90"]):
            args = ad.arguments()
            self.assertTrue(args.test)
            self.assertEqual(right_hand.WALL_DISTANCE, 0.55)
            self.assertEqual(right_hand.WALL_GAIN, 80)
            self.assertEqual(modecar.setting.LIDAR_FRONT_ANGLE, 90)
            self.assertEqual(ad.normalize_points([(math.pi / 2, 1)]), [(0, 1)])

    def test_scan_timeout_neutralizes_pwm(self):
        pwm = Mock()
        board_module = types.SimpleNamespace(PCA9685=Mock(return_value=pwm))
        fake_scanner = Mock()
        fake_scanner.snapshot.return_value = ([], 0.0, None)
        fake_scanner.thread.is_alive.return_value = False
        with patch.dict(sys.modules, {"ydlidar": Mock(), "Adafruit_PCA9685": board_module}), \
                patch.object(modecar, "Scanner", return_value=fake_scanner), \
                patch.object(ad.glob, "glob", return_value=[]), \
                patch.object(sys, "argv", ["AD_RightHand.py"]):
            with self.assertRaisesRegex(RuntimeError, "scan timeout"):
                ad.main()
        import setting
        self.assertEqual(pwm.set_pwm.call_args_list[-2].args,
                         (setting.CHANNEL_THROTTLE, 0, setting.THROTTLE_STOPPED_PWM))
        self.assertEqual(pwm.set_pwm.call_args_list[-1].args,
                         (setting.CHANNEL_STEERING, 0, setting.STEERING_CENTER_PWM))
        fake_scanner.close.assert_called_once()

    def test_main_sends_normalized_vehicle_command(self):
        car = Mock()
        raw = [(math.radians(angle), distance) for angle, distance in scan()]
        car.lidar_snapshot.side_effect = [(raw, ad.time.monotonic(), None),
                                         RuntimeError("end command test")]
        with patch.object(ad, "ModecarMini", return_value=car), \
                patch.object(ad, "StatusDisplay"), \
                patch.object(ad.glob, "glob", return_value=[]), \
                patch.object(sys, "argv", ["AD_RightHand.py", "--test"]):
            with self.assertRaisesRegex(RuntimeError, "end command test"):
                ad.main()
        steering, throttle = car.SendCommand.call_args.args
        self.assertAlmostEqual(steering, 0)
        self.assertAlmostEqual(throttle, ad.FORWARD_SPEED)
        car.close.assert_called_once()


class TimingTests(unittest.TestCase):
    def test_rate_subtracts_work_and_skips_missed_deadlines(self):
        stopped = Mock()
        with patch.object(ad.time, "monotonic", side_effect=[0.0, 0.03, 0.24]):
            rate = ad.ControlRate(10)
            rate.wait(stopped)
            rate.wait(stopped)
        self.assertAlmostEqual(stopped.wait.call_args_list[0].args[0], 0.07)
        self.assertAlmostEqual(stopped.wait.call_args_list[1].args[0], 0.06)

    def test_slow_display_does_not_block_latest_state_update(self):
        printing = threading.Event()
        release = threading.Event()
        published = threading.Event()
        display = ad.StatusDisplay()
        display.update("OLD", 0, 0, 100, 1)

        def slow_print(*args, **kwargs):
            printing.set()
            release.wait(2)

        def publish():
            display.update("LATEST", 50, 10, 100, 2)
            published.set()

        with patch("builtins.print", side_effect=slow_print):
            display.thread.start()
            worker = threading.Thread(target=publish, daemon=True)
            try:
                self.assertTrue(printing.wait(1))
                worker.start()
                self.assertTrue(published.wait(0.2), "端末出力が状態更新を妨げています")
                self.assertEqual(display.latest, ("LATEST", 50, 10, 100, 2, ""))
            finally:
                release.set()
                display.close()
                if worker.ident is not None:
                    worker.join(timeout=1)
        self.assertFalse(display.thread.is_alive())

    def test_main_control_runs_near_50ms_with_processing_load(self):
        scanner = Mock()
        scanner.thread.is_alive.return_value = False
        ticks = []
        raw = [(math.radians(angle), distance) for angle, distance in scan()]

        def snapshot():
            ticks.append(ad.time.monotonic())
            if len(ticks) == 5:
                raise RuntimeError("end timing test")
            ad.time.sleep(0.025)
            return raw, ticks[-1], None

        scanner.snapshot.side_effect = snapshot
        with patch.dict(sys.modules, {"ydlidar": Mock()}), \
                patch.object(modecar, "Scanner", return_value=scanner), \
                patch.object(ad, "StatusDisplay") as display, \
                patch.object(ad.glob, "glob", return_value=[]), \
                patch.object(sys, "argv", ["AD_RightHand.py", "--test"]):
            with self.assertRaisesRegex(RuntimeError, "end timing test"):
                ad.main()
        intervals = [b - a for a, b in zip(ticks, ticks[1:])]
        self.assertAlmostEqual(sum(intervals) / len(intervals), 0.05, delta=0.015)
        self.assertEqual(display.return_value.update.call_count, 4)
        display.return_value.close.assert_called_once()


class JoyconTests(unittest.TestCase):
    def setUp(self):
        with patch.object(joycon_module.os, "open", return_value=123):
            self.joy = ad.Joycon("/dev/input/js0")

    def event(self, value, event_type, number):
        self.joy.feed(self.joy.EVENT.pack(0, value, event_type, number))

    def test_button_hold_release_and_other_button(self):
        self.assertEqual(self.joy.override(30, 18, 0.15), (30, 0))
        self.event(1, self.joy.BUTTON, 1)
        self.assertEqual(self.joy.override(30, 18, 0.15), (30, 0))
        self.event(1, self.joy.BUTTON, 0)
        self.assertEqual(self.joy.override(30, 18, 0.15), (30, 18))
        self.event(0, self.joy.BUTTON, 0)
        self.assertEqual(self.joy.override(30, 18, 0.15), (30, 0))

    def test_independent_axis_overrides_and_return_to_auto(self):
        self.event(1, self.joy.BUTTON, 0)
        self.event(-32768, self.joy.AXIS, 0)
        self.assertEqual(self.joy.override(30, 18, 0.15), (-100, 18))
        self.event(32767, self.joy.AXIS, 4)
        self.assertEqual(self.joy.override(30, 18, 0.15), (-100, -100))
        self.event(0, self.joy.AXIS, 0)
        self.event(4000, self.joy.AXIS, 4)
        self.assertEqual(self.joy.override(30, 18, 0.15), (30, 18))

    def test_manual_throttle_overrides_without_auto_button(self):
        self.event(-32768, self.joy.AXIS, 4)
        self.assertEqual(self.joy.override(30, 18, 0.15), (30, 100))
        self.event(0, self.joy.AXIS, 4)
        self.assertEqual(self.joy.override(30, 18, 0.15), (30, 0))

    def test_analog_one_and_four_mapping_and_throttle_direction(self):
        with patch.object(sys, "argv", ["AD_RightHand.py", "--test"]):
            args = ad.arguments()
        self.assertEqual((args.joystick_x_axis, args.joystick_y_axis), (0, 4))
        self.event(32767, self.joy.AXIS, 0)
        self.event(-32768, self.joy.AXIS, 4)
        self.assertEqual(self.joy.override(0, 0, 0.1), (100, 100))
        self.event(-32768, self.joy.AXIS, 0)
        self.event(32767, self.joy.AXIS, 4)
        self.assertEqual(self.joy.override(0, 0, 0.1), (-100, -100))
        self.event(-32768, self.joy.AXIS, 1)
        self.event(32767, self.joy.AXIS, 3)
        self.assertEqual(self.joy.override(0, 0, 0.1), (-100, -100))

    def test_both_axis_signs_and_deadzone_match_pwm_conversion(self):
        self.joy.enabled = True
        deadzone = ad.JOYSTICK_DEADZONE
        self.assertEqual(deadzone, 0.1)
        for value, expected in ((18022, 50), (-18022, -50),
                                (32767, 100), (-32768, -100)):
            with self.subTest(value=value):
                self.joy.x, self.joy.y = value, 0
                self.assertEqual(self.joy.override(30, 18, deadzone), (expected, 18))
                self.joy.x, self.joy.y = 0, value
                self.assertEqual(self.joy.override(30, 18, deadzone), (30, -expected))
        for value in (-3276, 0, 3276):
            self.joy.x = self.joy.y = value
            self.assertEqual(self.joy.override(30, 18, deadzone), (30, 18))

    def test_custom_deadzone_applies_to_each_axis(self):
        self.joy.enabled = True
        self.joy.x = self.joy.y = 6000
        self.assertEqual(self.joy.override(30, 18, 0.2), (30, 18))
        self.assertEqual(self.joy.override(30, 18, 0.1), (9, -9))

    def test_initial_events_and_partial_reads(self):
        data = self.joy.EVENT.pack(0, 16384, self.joy.AXIS | self.joy.INIT, 0)
        self.joy.feed(data[:3])
        self.assertEqual(self.joy.x, 0)
        self.joy.feed(data[3:])
        self.assertEqual(self.joy.x, 16384)

    def test_disconnect_stops_instead_of_falling_back_to_auto(self):
        self.joy.enabled = True
        self.joy.y = -32767
        with patch.object(joycon_module.select, "select", return_value=([123], [], [])), \
                patch.object(joycon_module.os, "read", return_value=b""):
            with self.assertRaisesRegex(RuntimeError, "ジョイコン切断"):
                self.joy.poll()
        self.assertFalse(self.joy.enabled)
        self.assertEqual(self.joy.override(30, 18, 0.15), (30, 0))

    def test_main_keeps_manual_steering_when_throttle_is_zero(self):
        pwm = Mock()
        board = types.SimpleNamespace(PCA9685=Mock(return_value=pwm))
        scanner = Mock()
        raw = [(math.radians(angle), distance) for angle, distance in scan()]
        scanner.snapshot.side_effect = [(raw, ad.time.monotonic(), None),
                                        RuntimeError("end test")]
        scanner.thread.is_alive.return_value = False
        self.joy.x = 32767
        with patch.dict(sys.modules, {"ydlidar": Mock(), "Adafruit_PCA9685": board}), \
                patch.object(modecar, "Scanner", return_value=scanner), \
                patch.object(ad, "Joycon", return_value=self.joy), \
                patch.object(self.joy, "start"), patch.object(self.joy, "close"), \
                patch.object(ad.glob, "glob", return_value=["/dev/input/js0"]), \
                patch.object(sys, "argv", ["AD_RightHand.py"]):
            with self.assertRaisesRegex(RuntimeError, "end test"):
                ad.main()
        import setting
        self.assertEqual(pwm.set_pwm.call_args_list[2].args,
                         (setting.CHANNEL_THROTTLE, 0, setting.THROTTLE_STOPPED_PWM))
        self.assertEqual(pwm.set_pwm.call_args_list[3].args,
                         (setting.CHANNEL_STEERING, 0, setting.STEERING_RIGHT_PWM))

    def test_test_option_does_not_initialize_pwm(self):
        board = Mock()
        scanner = Mock()
        scanner.snapshot.side_effect = RuntimeError("end test")
        scanner.thread.is_alive.return_value = False
        with patch.dict(sys.modules, {"ydlidar": Mock(), "Adafruit_PCA9685": board}), \
                patch.object(modecar, "Scanner", return_value=scanner), \
                patch.object(ad.glob, "glob", return_value=[]), \
                patch.object(sys, "argv", ["AD_RightHand.py", "--test"]):
            with self.assertRaisesRegex(RuntimeError, "end test"):
                ad.main()
        board.PCA9685.assert_not_called()


if __name__ == "__main__":
    unittest.main()
