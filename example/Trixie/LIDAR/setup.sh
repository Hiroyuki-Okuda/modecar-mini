#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PYTHON=/usr/bin/python3
SDK_DIR="${YDLIDAR_SDK_DIR:-${HOME}/YDLidar-SDK}"

if [[ "${EUID}" -eq 0 ]]; then
    echo "Run this script as your login user, without sudo." >&2
    exit 1
fi

if [[ ! -f "${SDK_DIR}/setup.py" || ! -f "${SDK_DIR}/CMakeLists.txt" ]]; then
    echo "YDLidar SDK source not found in: ${SDK_DIR}" >&2
    echo "Set YDLIDAR_SDK_DIR to the directory containing setup.py and CMakeLists.txt." >&2
    exit 1
fi

packages=(build-essential cmake swig python3-dev python3-pip python3-pygame)
missing_packages=()
for package in "${packages[@]}"; do
    if ! dpkg-query -W -f='${db:Status-Status}' "${package}" 2>/dev/null | grep -qx installed; then
        missing_packages+=("${package}")
    fi
done

if (( ${#missing_packages[@]} > 0 )); then
    echo "Installing system build dependencies..."
    sudo apt-get update
    sudo apt-get install -y "${missing_packages[@]}"
else
    echo "System build dependencies are already installed."
fi

USER_SITE="$("${PYTHON}" -m site --user-site)"
echo "Building and installing the YDLidar Python SDK into: ${USER_SITE}"
"${PYTHON}" -m pip install --target "${USER_SITE}" --upgrade "${SDK_DIR}"

echo "Checking runtime libraries and Pygame rendering..."
"${PYTHON}" - <<'PY'
import os

import pygame
import ydlidar

print("YDLidar SDK import: OK")

if not os.environ.get("DISPLAY") and not os.environ.get("WAYLAND_DISPLAY"):
    os.environ.setdefault("SDL_VIDEODRIVER", "dummy")

pygame.display.init()
pygame.font.init()
screen = pygame.display.set_mode((1, 1))
screen.fill((0, 0, 0))
pygame.draw.circle(screen, (255, 255, 255), (0, 0), 1)
pygame.font.Font(None, 12).render("OK", True, (255, 255, 255))
pygame.display.flip()
print(
    f"Pygame {pygame.version.ver} / SDL {pygame.get_sdl_version()}: "
    "display, drawing, and fonts OK"
)
pygame.quit()
PY
if [[ ! -e /dev/serial0 ]]; then
    echo "Warning: /dev/serial0 was not found. Check the Raspberry Pi UART configuration before running the test." >&2
fi

if ! id -nG "${USER:-$(id -un)}" | tr ' ' '\n' | grep -qx dialout; then
    echo "Warning: the current user is not in the dialout group; serial access may be denied." >&2
    echo "Add the user with: sudo usermod -aG dialout ${USER:-$(id -un)}" >&2
    echo "Log out and back in for the group change to take effect." >&2
fi

echo
echo "Setup complete. Run the LiDAR test with:"
echo "  ${PYTHON} ${SCRIPT_DIR}/test_lidar.py"
echo "Run the live point-cloud viewer with:"
echo "  ${PYTHON} ${SCRIPT_DIR}/plot_lidar.py"
