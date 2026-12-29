# カメラ撮影テスト

## PythonとOpenCVのサンプル

`capture_opencv.py` はPythonのPicamera2でカメラ画像をNumPy配列として取得し、OpenCVでグレースケールに変換してからJPEGに保存します。

`example/Trixie` から、普段のログインユーザーで実行します。`setup.sh` はAPTでPicamera2とOpenCVを導入します。仮想環境は不要です。

```bash
bash CAMERA/setup.sh
/usr/bin/python3 CAMERA/capture_opencv.py
```

カレントディレクトリに `camera_color.jpg`（元のカラー画像）と `camera_gray.jpg`（OpenCVで変換した画像）ができます。同名ファイルは上書きされます。画像は640×480ピクセルです。ウィンドウを開かないのでSSHからも利用できます。

コードは「カメラ設定 → 撮影 → 配列取得 → OpenCVで変換 → JPEG保存」の順です。`image` がOpenCVで扱えるBGRの画像配列です。画像処理を追加するときは、`cv2.cvtColor()` の周辺を編集してください。

Picamera2の `RGB888` は配列上ではBGR順になります。[公式マニュアル](https://pip-assets.raspberrypi.com/categories/652-raspberry-pi-camera-module-2/documents/RP-008156-DS-8-picamera2-manual.pdf)の画像フォーマットの説明を参照してください。

## Bashのサンプル

`capture_jpg.sh` は `rpicam-still` で静止画を1枚撮影し、JPEGファイルに保存します。プレビューを表示しないため、SSHからも実行できます。

## 準備

Raspberry Pi OS Trixieでカメラを接続し、次のコマンドで認識を確認します。`rpicam-still` がない場合は `sudo apt install rpicam-apps` で導入してください。

```bash
rpicam-still --list-cameras
```

## 撮影

`example/Trixie` から実行します。

```bash
# カレントディレクトリに撮影日時付きのJPEGを保存
bash CAMERA/capture_jpg.sh

# 保存先を指定
bash CAMERA/capture_jpg.sh test.jpg
```

起動後、露出・ホワイトバランスの調整用に約2秒待ってから撮影します。解像度はカメラと `rpicam-still` の既定値に従います。保存先の親ディレクトリは事前に作成してください。同名ファイルを指定すると上書きされます。撮影に失敗すると終了コードが非ゼロになり、保存完了メッセージは表示されません。

[Raspberry Pi公式カメラソフトウェアの説明](https://www.raspberrypi.com/documentation/accessories/camera-software.html)
