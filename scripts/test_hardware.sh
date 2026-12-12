#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "=== I2C Devices (PCA9685 should appear at 0x40) ==="
if [[ -e /dev/i2c-1 ]]; then
  i2cdetect -y 1 || true
else
  echo "[WARN] /dev/i2c-1 not found. Run setup_pi.sh and reboot."
fi

echo ""
echo "=== Video Devices ==="
ls -l /dev/video0 2>/dev/null || echo "[WARN] /dev/video0 missing"

echo ""
echo "=== Audio Devices ==="
arecord -l || true
aplay -l || true

echo ""
echo "=== Running C++ Calibration & AI/TTS Test ==="
if [[ -x "${ROOT_DIR}/build/ninja_robot_calib" ]]; then
  "${ROOT_DIR}/build/ninja_robot_calib" all "${ROOT_DIR}"
else
  echo "[WARN] Binary not built yet. Run: sudo bash ${ROOT_DIR}/scripts/setup_pi.sh"
fi
