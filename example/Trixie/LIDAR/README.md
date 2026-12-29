# YDLidar T-mini Plus テスト

`test_lidar.py` はUART接続のYDLidar T-mini Plusから10スキャン分の点群を取得し、角度・距離・強度をテキスト表示します。
`plot_lidar.py` は取得中の点群をPygameのウィンドウにリアルタイム表示します。

## セットアップと実行

Raspberry Pi OS Trixie のデスクトップ上で，`example/Trixie` の下にある `LIDAR` ディレクトリからセットアップスクリプトを実行します。システムのビルド依存パッケージをインストールし、YDLidar SDKとPygameから専用の `.venv` 環境を作成します。セットアップ時にSDKのimport、Pygameの表示・描画・フォント初期化、およびPythonパッケージ依存関係を確認します。

```bash
cd LIDAR
./setup.sh
```

セットアップ完了後、次のコマンドで実行します。

```bash
.venv/bin/python test_lidar.py
```

点群ビューアは次のコマンドで起動します。

```bash
.venv/bin/python plot_lidar.py
```

点群はデフォルトで左右反転ON、回転角度+90度で表示します。左上の「LR FLIP」ボタンで左右反転を切り替えられます。マウスホイールで原点を中心に拡大・縮小し、ボタン以外の場所を左ドラッグすると点群の向きを回転できます。ウィンドウサイズも変更できます。

セットアップスクリプトはSDKソースを `/home/pi/YDLidar-SDK` から読み込みます。別の場所にSDKソースがある場合は、`YDLIDAR_SDK_DIR` で指定できます。

```bash
YDLIDAR_SDK_DIR=/path/to/YDLidar-SDK ./setup.sh
```

## 接続設定

UARTポートには `/dev/serial0` を使います。シリアルポートへのアクセスには `dialout` グループへの所属が必要です。セットアップスクリプトは所属状況を確認し、必要な場合は設定方法を表示します。グループを追加した後は、一度ログアウトして再ログインしてください。

スクリプトはT-mini PlusのSDKサンプルに合わせ、230400 bps、Triangle方式、サンプルレート4 kHzを設定しています。ポートなどの共通設定は `../PWM/setting.py`，SDK への設定の適用は `lidar_config.py` を参照してください．
