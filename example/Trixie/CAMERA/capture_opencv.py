"""カメラ画像を取得し、OpenCVで処理してJPEGとして保存するサンプル。"""

import time

import cv2
from picamera2 import Picamera2


def main():
    # 1. カメラを準備する。sizeは（横幅, 高さ）をピクセルで指定する。
    # Picamera2のRGB888は、配列ではOpenCVが使うB, G, Rの順になる。
    camera = Picamera2()
    try:
        config = camera.create_still_configuration(
            main={"size": (640, 480), "format": "RGB888"}
        )
        camera.configure(config)

        # 2. 撮影を開始し、明るさやホワイトバランスが落ち着くまで待つ。
        camera.start()
        time.sleep(2)

        # 3. 画像をNumPy配列として取得する。そのままOpenCVに渡せる。
        # image.shapeは（高さ, 横幅, 色の成分数）で、ここでは(480, 640, 3)。
        image = camera.capture_array()
    finally:
        # エラーが起きた場合もカメラを解放する。
        camera.close()

    # 4. OpenCVでカラー画像をグレースケール（白黒の濃淡）に変換する。
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    print(f"取得した画像: shape={image.shape}, dtype={image.dtype}")

    # 5. 元のカラー画像と、処理後の画像をJPEGで保存する。
    # 保存先は、このスクリプトを実行したカレントディレクトリ。
    for filename, result in [("camera_color.jpg", image), ("camera_gray.jpg", gray)]:
        if not cv2.imwrite(filename, result):
            raise RuntimeError(f"画像を保存できませんでした: {filename}")
        print(f"保存しました: {filename}")


if __name__ == "__main__":
    main()
