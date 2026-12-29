#!/usr/bin/env bash
set -euo pipefail

PYTHON=/usr/bin/python3

if [[ "${EUID}" -eq 0 ]]; then
    echo "Run this script as your login user, without sudo." >&2
    exit 1
fi

packages=()
install_driver=0
if ! "${PYTHON}" -c 'import Adafruit_PCA9685' >/dev/null 2>&1; then
    install_driver=1
    if ! "${PYTHON}" -m pip --version >/dev/null 2>&1; then
        packages+=(python3-pip)
    fi
fi
if ! "${PYTHON}" -c 'import pygame' >/dev/null 2>&1; then
    packages+=(python3-pygame)
fi

if (( ${#packages[@]} > 0 )); then
    sudo apt-get update
    sudo apt-get install -y "${packages[@]}"
fi

if (( install_driver )); then
    user_site="$("${PYTHON}" -m site --user-site)"
    "${PYTHON}" -m pip install --target "${user_site}" --upgrade Adafruit-PCA9685
fi

"${PYTHON}" - <<'PY'
import Adafruit_PCA9685
import pygame

print(f"Adafruit_PCA9685: {Adafruit_PCA9685.__file__}")
print(f"Pygame: {pygame.version.ver}")
PY
