"""実機を動かさず、入力・SDK・PWMの待ちと終了時の競合を検証する。"""

import ctypes
import os
import threading
import time
import unittest
from unittest.mock import Mock, patch

import AD_RightHand as ad
import ModecarMini as modecar
from command_output import CommandOutput
from joycon import Joycon


def gil_holding_scanner(connection, stopped, options):
    # PyDLLはGILを保持する。実SDKのC呼び出し待ちをハードなしで再現。
    connection.send(([(0, options["LIDAR_MAX_RANGE"])], time.monotonic(), None))
    ctypes.PyDLL(None).usleep(400_000)
    connection.send(([(1, 1)], time.monotonic(), None))
    stopped.wait(2)
    connection.close()


def exited_scanner(connection, stopped, options):
    connection.close()


def stuck_scanner(connection, stopped, options):
    connection.send(([], time.monotonic(), None))
    ctypes.PyDLL(None).usleep(5_000_000)


def wait_until(predicate, timeout=2):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.002)
    return False


class ConcurrentOutputTests(unittest.TestCase):
    def test_slow_write_does_not_block_submit_and_pending_is_latest_only(self):
        entered, release, latest_written = (threading.Event() for _ in range(3))
        commands = []

        def send(steering, throttle):
            commands.append((steering, throttle))
            if len(commands) == 1:
                entered.set()
                release.wait(2)
            else:
                latest_written.set()

        car = Mock(SendCommand=Mock(side_effect=send))
        output = CommandOutput(car, timeout=2)
        output.thread.start()
        try:
            output.submit(0, 0.1)
            self.assertTrue(entered.wait(1))
            before = time.monotonic()
            output.submit(0.5, 0.2)
            output.submit(-0.5, 0)
            self.assertLess(time.monotonic() - before, 0.05)
            self.assertEqual(commands, [(0, 0.1)])
            release.set()
            self.assertTrue(latest_written.wait(1))
        finally:
            release.set()
            output.close()
        self.assertEqual(commands, [(0, 0.1), (-0.5, 0)])
        car.Stop.assert_called_once()

    def test_close_discards_pending_and_stop_is_last_without_concurrent_io(self):
        entered, release = threading.Event(), threading.Event()
        actions = []

        def send(*command):
            actions.append(("send", command))
            entered.set()
            release.wait(2)

        car = Mock(SendCommand=Mock(side_effect=send),
                   Stop=Mock(side_effect=lambda: actions.append(("stop", ()))))
        output = CommandOutput(car)
        output.thread.start()
        closer = threading.Thread(target=output.close)
        try:
            output.submit(0, 0.2)
            self.assertTrue(entered.wait(1))
            output.submit(1, 1)
            closer.start()
            self.assertTrue(wait_until(lambda: output.closed))
            self.assertFalse(car.Stop.called)
        finally:
            release.set()
            closer.join(2)
        self.assertFalse(closer.is_alive())
        self.assertEqual(actions, [("send", (0, 0.2)), ("stop", ())])

    def test_watchdog_stops_and_latches_error(self):
        car = Mock()
        output = CommandOutput(car, timeout=0.06)
        output.thread.start()
        output.submit(0, 0.2)
        self.assertTrue(wait_until(lambda: car.Stop.called))
        with self.assertRaisesRegex(RuntimeError, "watchdog"):
            output.submit(0, 1)
        with self.assertRaisesRegex(RuntimeError, "watchdog"):
            output.close()
        self.assertFalse(output.thread.is_alive())

    def test_write_failure_stops_and_reaches_control_loop(self):
        car = Mock(SendCommand=Mock(side_effect=OSError("I2C failed")))
        output = CommandOutput(car)
        output.thread.start()
        output.submit(0, 0.2)
        self.assertTrue(wait_until(lambda: car.Stop.called))
        with self.assertRaisesRegex(RuntimeError, "I2C failed"):
            output.snapshot()
        with self.assertRaisesRegex(RuntimeError, "I2C failed"):
            output.close()

    def test_main_keeps_20hz_when_pwm_takes_120ms_and_reuses_scan(self):
        ticks = []
        raw = [(0, 2)]
        stamp = time.monotonic()

        def snapshot():
            ticks.append(time.monotonic())
            if len(ticks) == 9:
                raise RuntimeError("end test")
            return raw, stamp, None

        car = Mock(lidar_snapshot=Mock(side_effect=snapshot),
                   SendCommand=Mock(side_effect=lambda *_: time.sleep(0.12)))
        with patch.object(ad, "ModecarMini", return_value=car), \
                patch.object(ad, "StatusDisplay"), \
                patch.object(ad.glob, "glob", return_value=[]), \
                patch.object(ad.right_hand, "decide", return_value=(0, 18, "TEST")) as decide, \
                patch.object(ad.sys, "argv", ["AD_RightHand.py", "--test"]):
            with self.assertRaisesRegex(RuntimeError, "end test"):
                ad.main()
        intervals = [b - a for a, b in zip(ticks, ticks[1:])]
        self.assertAlmostEqual(sum(intervals) / len(intervals), 0.05, delta=0.015)
        self.assertLess(max(intervals), 0.09)
        self.assertLess(car.SendCommand.call_count, 8)
        decide.assert_called_once()
        car.Stop.assert_called_once()
        car.close.assert_called_once()


class InputThreadTests(unittest.TestCase):
    def test_input_is_drained_without_control_poll_and_disconnect_resets_state(self):
        reader, writer = os.pipe()
        os.set_blocking(reader, False)
        with patch("joycon.os.open", return_value=reader):
            joy = Joycon("fake")
        joy.start()
        try:
            events = b"".join(joy.EVENT.pack(0, value, joy.AXIS, 0)
                              for value in range(500))
            events += joy.EVENT.pack(0, -32767, joy.AXIS, 4)
            events += joy.EVENT.pack(0, 1, joy.BUTTON, 0)
            os.write(writer, events)
            self.assertTrue(wait_until(lambda: joy.snapshot().enabled))
            state = joy.snapshot()
            self.assertEqual((state.x, state.y), (499, -32767))
            self.assertEqual(state.override(0, 18, 0.1), (0, 100))
            self.assertIsNotNone(state.received_at)
            os.write(writer, joy.EVENT.pack(0, 0, joy.BUTTON, 0)
                     + joy.EVENT.pack(0, 0, joy.AXIS, 4))
            self.assertTrue(wait_until(lambda: joy.snapshot().y == 0))
            self.assertEqual(joy.override(0, 18, 0.1), (0, 0))
            os.close(writer)
            writer = None
            self.assertTrue(wait_until(lambda: joy.snapshot().error is not None))
            self.assertEqual(joy.override(0, 18, 0.1), (0, 0))
        finally:
            if writer is not None:
                os.close(writer)
            joy.close()
        self.assertFalse(joy.thread.is_alive())


class ScannerProcessTests(unittest.TestCase):
    def test_close_reaps_sdk_even_when_read_does_not_return(self):
        scanner = modecar.Scanner()
        with patch.object(modecar, "_scan_process", stuck_scanner):
            scanner.thread.start()
            try:
                self.assertTrue(wait_until(lambda: scanner.snapshot()[1] is not None))
            finally:
                started = time.monotonic()
                scanner.close()
        self.assertLess(time.monotonic() - started, 1.5)
        self.assertFalse(scanner.thread.is_alive())

    def test_gil_holding_sdk_cannot_stall_parent_and_spawn_receives_settings(self):
        scanner = modecar.Scanner()
        with patch.object(modecar, "_scan_process", gil_holding_scanner), \
                patch.object(modecar.setting, "LIDAR_MAX_RANGE", 7.0):
            scanner.thread.start()
            try:
                self.assertTrue(wait_until(lambda: scanner.snapshot()[1] is not None))
                self.assertEqual(scanner.snapshot()[0], [(0, 7.0)])
                started = time.monotonic()
                stopped = threading.Event()
                rate = ad.ControlRate(20)
                for _ in range(4):
                    rate.wait(stopped)
                elapsed = time.monotonic() - started
                self.assertLess(elapsed, 0.3)
                self.assertGreater(elapsed, 0.18)
                self.assertEqual(scanner.snapshot()[0], [(0, 7.0)])
                self.assertTrue(wait_until(lambda: scanner.snapshot()[0] == [(1, 1)]))
            finally:
                scanner.close()
        self.assertFalse(scanner.thread.is_alive())

    def test_unexpected_child_exit_is_reported(self):
        scanner = modecar.Scanner()
        with patch.object(modecar, "_scan_process", exited_scanner):
            scanner.thread.start()
            try:
                self.assertTrue(wait_until(lambda: bool(scanner.snapshot()[2])))
            finally:
                scanner.close()
        self.assertFalse(scanner.thread.is_alive())


if __name__ == "__main__":
    unittest.main()
