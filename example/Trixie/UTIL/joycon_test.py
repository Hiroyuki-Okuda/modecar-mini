import glob
import os
import select
import struct
import time


JOYSTICK_EVENT = struct.Struct("IhBB")
JS_EVENT_BUTTON = 0x01
JS_EVENT_AXIS = 0x02
JS_EVENT_INIT = 0x80
# F710の左右スティック4軸。Linux軸2・5はトリガーなので除外する。
# 表示するAXIS1〜4に対応するLinuxイベント番号（0始まり）。
ANALOG_AXES = (0, 1, 3, 4)
BUTTON_COUNT = 8  # 表示BUTTON1〜8はLinuxボタン番号0〜7に対応
PRINT_INTERVAL = 0.2


def print_status(axes: list[int], buttons: list[int]) -> None:
    axis_text = " ".join(
        f"AXIS{index + 1}:{value:+6d}" for index, value in enumerate(axes)
    )
    button_text = " ".join(
        f"BUTTON{index + 1}:{value}" for index, value in enumerate(buttons)
    )
    print(f"{axis_text} | {button_text}", flush=True)


def main() -> None:
    joystick_paths = sorted(glob.glob("/dev/input/js*"))
    if not joystick_paths:
        raise RuntimeError("ジョイコンが見つかりません (/dev/input/js*)。")

    joystick_path = joystick_paths[0]
    joystick_fd = os.open(joystick_path, os.O_RDONLY | os.O_NONBLOCK)
    axes = [0] * len(ANALOG_AXES)
    buttons = [0] * BUTTON_COUNT
    event_buffer = bytearray()

    try:
        print(f"ジョイコン: {joystick_path}")
        print("AXIS1〜4: Linux軸番号 " + ", ".join(map(str, ANALOG_AXES)))
        print("BUTTON1〜8: Linuxボタン番号0〜7 (0:離している / 1:押している)")
        print("軸の生値: -32767〜32767（最小-32768の場合あり） / 0.2秒間隔 / Ctrl+Cで終了")
        print_status(axes, buttons)
        last_print = time.monotonic()
        while True:
            timeout = max(0.0, PRINT_INTERVAL - (time.monotonic() - last_print))
            readable, _, _ = select.select([joystick_fd], [], [], timeout)
            if readable:
                try:
                    data = os.read(joystick_fd, JOYSTICK_EVENT.size * 64)
                except BlockingIOError:
                    data = None
                if data == b"":
                    raise RuntimeError("ジョイコンが切断されました。")
                if data:
                    event_buffer.extend(data)

            while len(event_buffer) >= JOYSTICK_EVENT.size:
                _, value, event_type, number = JOYSTICK_EVENT.unpack_from(
                    event_buffer
                )
                del event_buffer[:JOYSTICK_EVENT.size]

                event_type &= ~JS_EVENT_INIT
                if event_type == JS_EVENT_AXIS and number in ANALOG_AXES:
                    axes[ANALOG_AXES.index(number)] = value
                elif event_type == JS_EVENT_BUTTON and number < BUTTON_COUNT:
                    buttons[number] = int(bool(value))

            now = time.monotonic()
            if now - last_print >= PRINT_INTERVAL:
                print_status(axes, buttons)
                last_print = now
    except KeyboardInterrupt:
        print("\n終了しました。")
    finally:
        os.close(joystick_fd)


if __name__ == "__main__":
    main()
