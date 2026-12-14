#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [[ "${EUID}" -ne 0 ]]; then
  echo "Please run with sudo: sudo bash $0"
  exit 1
fi

REAL_USER="${SUDO_USER:-roboroid}"

echo "=== [1/5] Installing C++ build dependencies (Debian 13 / Raspberry Pi OS Trixie) ==="
apt-get update
apt-get install -y \
  build-essential \
  cmake \
  ninja-build \
  pkg-config \
  git \
  curl \
  i2c-tools \
  alsa-utils \
  libopencv-dev \
  libcurl4-openssl-dev \
  libssl-dev \
  libasound2-dev \
  libgpiod-dev \
  libi2c-dev \
  libmpg123-dev \
  nlohmann-json3-dev \
  qt6-base-dev

echo "=== [2/5] Enabling I2C (PCA9685) & Hardware UART (HC-05) ==="
raspi-config nonint do_i2c 0
raspi-config nonint do_serial_cons 1
raspi-config nonint do_serial_hw 0

# Ensure user belongs to hardware groups
usermod -aG i2c,gpio,dialout,video,audio "${REAL_USER}" || true

# Disable Wi-Fi power saving so Raspberry Pi 4B never stalls voice/LLM packets
if command -v iw >/dev/null 2>&1; then
  iw dev wlan0 set power_save off >/dev/null 2>&1 || true
fi
if [[ -d /etc/NetworkManager/conf.d ]]; then
  printf "[connection]\nwifi.powersave = 2\n" > /etc/NetworkManager/conf.d/99-wifi-powersave-off.conf
fi
if command -v tailscale >/dev/null 2>&1; then
  tailscale set --accept-dns=false >/dev/null 2>&1 || true
fi

echo "=== [3/5] Downloading OpenCV Zoo ONNX Models ==="
sudo -u "${REAL_USER}" bash "${ROOT_DIR}/scripts/download_models.sh"

echo "=== [4/5] Building C++ Ninja Robot Binaries (Release) ==="
sudo -u "${REAL_USER}" cmake -S "${ROOT_DIR}" -B "${ROOT_DIR}/build" -G Ninja -DCMAKE_BUILD_TYPE=Release
sudo -u "${REAL_USER}" cmake --build "${ROOT_DIR}/build" -j"$(nproc)"

echo "=== [5/5] Hardware Quick Scan ==="
if [[ -e /dev/i2c-1 ]]; then
  i2cdetect -y 1 || true
else
  echo "Note: /dev/i2c-1 will appear after reboot (i2c_arm=on was just enabled)."
fi

echo ""
echo "Setup complete!"
echo "  Run calibration/test: ${ROOT_DIR}/build/ninja_robot_calib all ${ROOT_DIR}"
echo "  Run full robot app:   ${ROOT_DIR}/build/ninja_robot --root ${ROOT_DIR}"
echo "  (Reboot once if /dev/i2c-1 or /dev/serial0 was newly enabled.)"
