# YDLidar T-mini Plus テスト

`test_lidar.py` はUART接続のYDLidar T-mini Plusから10スキャン分の点群を取得し、角度・距離・強度をテキスト表示します。
`plot_lidar.py` は取得中の点群をPygameのウィンドウにリアルタイム表示します。

## セットアップと実行

Raspberry Pi OS Trixie 上で，`example/Trixie/LIDAR` から普段のログインユーザーでセットアップします．スクリプト全体に `sudo` を付ける必要はありません．必要なシステムパッケージのインストール時だけスクリプトが `sudo` を使います．YDLidar の Python バインディングはログインユーザーの Python パッケージ領域（`python3 -m site --user-site`）に入り，Pygame は APT の `python3-pygame` を使います．SSH からも実行でき，画面がない場合の描画チェックには SDL のダミードライバーを使います．

```bash
cd example/Trixie/LIDAR
./setup.sh
```

セットアップ完了後，同じユーザーの `python3` でテキスト出力のテストを実行します．仮想環境を有効にしている場合は，先に `deactivate` してください．

```bash
python3 test_lidar.py
```

点群ビューアは Pi のデスクトップ上で起動します．

```bash
python3 plot_lidar.py
```

点群はデフォルトで左右反転ON、回転角度+90度で表示します。左上の「LR FLIP」ボタンで左右反転を切り替えられます。マウスホイールで原点を中心に拡大・縮小し、ボタン以外の場所を左ドラッグすると点群の向きを回転できます。ウィンドウサイズも変更できます。

SDK ソースの既定の場所は `~/YDLidar-SDK` です．ソースがない場合は [Trixie セットアップ](https://github.com/Hiroyuki-Okuda/modecar-mini/wiki/Setup_RPiOS_Trixie) に従って，固定した SDK を取得します．別の場所にある場合は，`setup.py` と `CMakeLists.txt` があるディレクトリを `YDLIDAR_SDK_DIR` で指定します．

```bash
YDLIDAR_SDK_DIR=/path/to/YDLidar-SDK ./setup.sh
```

## 接続設定

UARTポートには `/dev/serial0` を使います。シリアルポートへのアクセスには `dialout` グループへの所属が必要です。セットアップスクリプトは所属状況を確認し、必要な場合は設定方法を表示します。グループを追加した後は、一度ログアウトして再ログインしてください。

スクリプトはT-mini PlusのSDKサンプルに合わせ、230400 bps、Triangle方式、サンプルレート4 kHzを設定しています。ポートなどの共通設定は `../PWM/setting.py`，SDK への設定の適用は `lidar_config.py` を参照してください．
