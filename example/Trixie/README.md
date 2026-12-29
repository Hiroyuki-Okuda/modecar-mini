# ModeCarMini サンプル — Raspberry Pi OS Trixie 64-bit

ModeCarMini HBX のサンプルです．OS と配線の準備は [Trixie セットアップ](https://github.com/Hiroyuki-Okuda/modecar-mini/wiki/Setup_RPiOS_Trixie)を参照してください．以下は `example/Trixie` を作業ディレクトリとします．

| フォルダ | 主なプログラム | 内容 |
| --- | --- | --- |
| [`CAMERA/`](CAMERA/) | `capture_jpg.sh` | rpicam-stillで静止画を1枚撮影しJPEGで保存 |
| [`LIDAR/`](LIDAR/) | `test_lidar.py`，`plot_lidar.py` | T-mini Plus の10スキャンをテキスト表示，または Pygame で点群を表示 |
| [`UTIL/`](UTIL/) | `joycon_test.py`，`joycon.py` | ジョイスティックの軸・ボタンを確認し，自動走行に入力を渡す |
| [`PWM/`](PWM/) | `motor_interactive.py`，`motor_jog.py`，`joy_drive.py` | 数値入力，キー操作，ジョイスティックによる操舵と駆動．車体設定は `setting.py` |
| [`AD/`](AD/) | `AD_RightHand.py`，`ModecarMini.py`，`RightHandMethod.py` | 右壁追従，車両 API，制御ロジック，ハードウェアを使わないテスト |

各サンプルは隣接フォルダの設定やモジュールを参照します．4フォルダをまとめて配置し，LiDAR とジョイスティックを個別に確認してから，PWM の校正と右壁追従に進みます．

## LiDAR とジョイスティック

Wiki の手順で固定した YDLidar-SDK のソースを用意します．`setup.sh` は指定した SDK ソースから Python バインディングをビルドしてログインユーザーの Python パッケージ領域に入れます．Pygame は APT で導入します．仮想環境は不要です．セットアップとテキストの点群取得は SSH から実行できます．ウィンドウで点群を見る場合は，Pi のデスクトップ上で `plot_lidar.py` を実行します．

```bash
bash LIDAR/setup.sh
python3 LIDAR/test_lidar.py
python3 LIDAR/plot_lidar.py
python3 UTIL/joycon_test.py
```

## PWM と右壁追従の確認

**同梱の `PWM/setting.py` の ESC 停止値は `410` ですが，Wiki の車体では `410` で前進し，`368` を停止に使いました．** 駆動モーターを切り離すか駆動輪を浮かせ，バッテリーをすぐに切れる状態で，ESC の停止値・方向とステアの中央・可動範囲を確認して `setting.py` に反映してください．

Python の PWM サンプルは既存の `Adafruit_PCA9685` を使用します．実機出力を使う場合は，普段のユーザーで `PWM/setup.sh` を実行します．仮想環境は作らず，`Adafruit-PCA9685` をユーザーの Python パッケージ領域に入れます．Pygame が読み込めない場合は APT で `python3-pygame` を追加し，最後に両方の読み込みを確認します．旧ドライバーの Trixie 実機でのインストールと PWM 出力は，今回の掲載作業では再検証していません．[旧ドライバーの配布元](https://pypi.org/project/Adafruit-PCA9685/)

```bash
bash PWM/setup.sh
```

| コマンド | 操作 |
| --- | --- |
| `python3 PWM/motor_interactive.py` | 操舵・駆動の指令を数値で入力 |
| `python3 PWM/motor_jog.py` | W/S で駆動，A/D で操舵，N またはスペースで中立 |
| `python3 PWM/joy_drive.py` | ジョイスティックまたはキーボードで操作 |
| `python3 AD/AD_RightHand.py --test` | LiDAR とジョイスティックを読み，PWM を出さずに指令を表示 |

右壁追従の設定と実機運転は [AD の説明](AD/README.md)を参照してください．

## 同梱テスト

```bash
python3 -m unittest discover -s AD -p 'test_*.py'
```

一部のテストは Linux 専用の入力・プロセス処理を使います．また，右壁追従の一部のテストは目標距離 `0.45 m` を前提としていますが，同梱コードの初期値は `0.30 m` のため，期待値が一致しません．
