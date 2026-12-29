#!/usr/bin/env bash
# rpicam-stillで静止画を1枚撮影する。SSHでも利用可能。
set -euo pipefail

if [[ $# -gt 1 ]]; then
    echo "使い方: bash $0 [保存先.jpg]" >&2
    exit 2
fi
if [[ ${1:-} == --help || ${1:-} == -h ]]; then
    echo "使い方: bash $0 [保存先.jpg]"
    echo "省略時はカレントディレクトリに撮影日時付きのJPEGを保存します。"
    exit 0
fi

if ! command -v rpicam-still >/dev/null 2>&1; then
    echo "rpicam-stillが見つかりません。sudo apt install rpicam-apps で導入してください。" >&2
    exit 1
fi

output=${1:-"capture_$(date +%Y%m%d_%H%M%S_%N).jpg"}
case "$output" in
    *.[jJ][pP][gG]|*.[jJ][pP][eE][gG]) ;;
    *) echo "保存先には.jpgまたは.jpegを指定してください。" >&2; exit 2 ;;
esac

# 露出・ホワイトバランスの調整用に2秒待機。プレビューは表示しない。
rpicam-still --nopreview --timeout 2000 --encoding jpg --output "$output"
echo "保存しました: $output"
