#!/usr/bin/env bash
# Raspberry Pi OS TrixieのシステムPython用ライブラリをAPTで導入する。
set -euo pipefail

sudo apt-get update
sudo apt-get install -y python3-picamera2 python3-opencv

/usr/bin/python3 - <<'PY'
from picamera2 import Picamera2
import cv2

print("Picamera2の読み込みに成功しました。")
print(f"OpenCV: {cv2.__version__}")
PY
