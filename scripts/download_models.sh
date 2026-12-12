#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MODELS_DIR="${ROOT_DIR}/models"
mkdir -p "${MODELS_DIR}"

download_if_missing() {
  local filename="$1"
  local url="$2"
  local dest="${MODELS_DIR}/${filename}"
  if [[ -s "${dest}" ]]; then
    echo "[OK] ${filename} already exists ($(du -h "${dest}" | cut -f1))"
    return 0
  fi
  echo "[DL] Fetching ${filename}..."
  curl -fL --progress-bar "${url}" -o "${dest}.tmp"
  mv "${dest}.tmp" "${dest}"
  echo "[OK] Downloaded ${filename} ($(du -h "${dest}" | cut -f1))"
}

download_if_missing \
  "face_detection_yunet_2023mar.onnx" \
  "https://github.com/opencv/opencv_zoo/raw/main/models/face_detection_yunet/face_detection_yunet_2023mar.onnx"

download_if_missing \
  "face_recognition_sface_2021dec.onnx" \
  "https://github.com/opencv/opencv_zoo/raw/main/models/face_recognition_sface/face_recognition_sface_2021dec.onnx"

download_if_missing \
  "palm_detection_mediapipe_2023feb.onnx" \
  "https://github.com/opencv/opencv_zoo/raw/main/models/palm_detection_mediapipe/palm_detection_mediapipe_2023feb.onnx"

download_if_missing \
  "handpose_estimation_mediapipe_2023feb.onnx" \
  "https://github.com/opencv/opencv_zoo/raw/main/models/handpose_estimation_mediapipe/handpose_estimation_mediapipe_2023feb.onnx"

echo "All OpenCV Zoo ONNX models ready in ${MODELS_DIR}"
