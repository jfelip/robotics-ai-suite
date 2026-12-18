#!/usr/bin/env bash
# Runs inside the dev image from deployment/scripts/generate_semantic_models.sh.
set -euo pipefail
SRC=/src
SCR=/src/models/scripts
OUT=/out
[[ "${RPP_ACCEPT_YOLO26_LICENSE:-}" == "AGPL-3.0" ]] || { echo "license not accepted"; exit 1; }
work=/tmp/yolo_work; mkdir -p "$work"
unset PIP_CONSTRAINT
python3 -m venv "$work/venv"
py="$work/venv/bin/python"
"$py" -m pip install --no-cache-dir --upgrade pip
"$py" -m pip install --no-cache-dir --index-url https://download.pytorch.org/whl/cpu torch==2.13.0 torchvision==0.28.0
grep -vE '^(torch|torchvision)==' "$SRC/models/model_generation.requirements.txt" > "$work/requirements.txt"
"$py" -m pip install --no-cache-dir --requirement "$work/requirements.txt"
export PYTHONPATH="$SCR" PYTHONWARNINGS=ignore::DeprecationWarning
sources="$work/sources"; staging="$OUT/yolo26"
"$py" "$SCR/pin_yolo26_sources.py" --sources-dir "$sources" --lock "$SRC/models/yolo26_sources.lock.json" --sizes n,x --resume
for spec in "n fp16 1 640" "n fp16 2 640" "x fp16 1 1280"; do
  read -r size precision batch resolution <<< "$spec"
  "$py" "$SCR/generate_yolo26_models.py" --sources-dir "$sources" --staging-dir "$staging" \
    --sizes "$size" --precisions "$precision" --batches "$batch" --resolutions "$resolution" --resume
done
"$py" "$SCR/verify_yolo26_model_tree.py" --models-dir "$staging" --profile runtime_ready
echo "YOLO_DONE"
