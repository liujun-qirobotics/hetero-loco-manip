#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source install/setup.bash
deploy="${DEPLOY_ROOT:-/home/ub/wbc/LeggedManip_Deploy}"
export PYTHONDONTWRITEBYTECODE=1 YOLO_CONFIG_DIR="$PWD/log/yolo" MPLCONFIGDIR="$PWD/log/mpl"
mkdir -p log/vision/ggcnn_results log/yolo log/mpl
echo "GG-CNN rolling archive (last 10 requests with images): $PWD/ggcnn_results"
cd log/vision
exec "${GGCNN_PYTHON:-$HOME/miniconda3/envs/py310/bin/python}" "$deploy/src/perception/legged_ggcnn/preview.py" --weights "$deploy/third_party/downloads" "$@"
