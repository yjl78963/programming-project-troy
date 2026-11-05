#!/usr/bin/env bash
# Unattended detector update: record the C2 collection scenes, stop CARLA, export labels from all
# collection bags (C1 + C2), fine-tune YOLO with the 11/03 recipe. Run with CARLA already up.
#
#   scripts/collect_and_train.sh                      # defaults below, ~1.5-2 h
#   SKIP_RECORD=1 scripts/collect_and_train.sh        # bags already recorded: export + train only
#   EPOCHS=40 RUN=c2_test scripts/collect_and_train.sh
#   SCENES="scenarios/c2_36_*.yaml" VAL="seed24 seed31" DS=~/pp_datasets/c3_coco RUN=c3_coco EPOCHS=40 \
#      scripts/collect_and_train.sh
#
# Steps (each logged to $LOG; a failed step stops the script):
#   1. record_batch.sh DETECT=false on scenarios/c2_*.yaml -> $OUT  (failed scenes are skipped)
#   2. pkill CARLA so training gets the whole GPU
#   3. export_yolo_labels.py on every ~/pp_bags/*_collect folder -> $DS (COCO ids, val = seed24)
#   4. yolo detect train (freeze 10, AdamW lr0 0.001, imgsz 1280) -> ~/pp_runs/$RUN
# Afterwards: compare with scripts/eval_detector.py --sweep (docs/setup.md).
set -u
REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO"
DATE=$(date +%Y%m%d)
OUT="${OUT:-$HOME/pp_bags/${DATE}_collect}"
DS="${DS:-$HOME/pp_datasets/c2_coco}"
RUN="${RUN:-c2_coco}"
EPOCHS="${EPOCHS:-60}"
MODEL="${MODEL:-$HOME/pp_models/yolo11n.pt}"
SCENES="${SCENES:-scenarios/c2_*.yaml}"
VAL="${VAL:-seed24}"   # bag-name parts that go to val (space separated)
MIN_FREE_GB="${MIN_FREE_GB:-60}"
mkdir -p "$HOME/pp_runs"
LOG="$HOME/pp_runs/${RUN}_pipeline.log"
exec > >(tee -a "$LOG") 2>&1
step() { echo; echo "===== $(date '+%H:%M:%S') $* ====="; }

step "start: out=$OUT dataset=$DS run=$RUN epochs=$EPOCHS scenes=$SCENES val=$VAL"
free_gb=$(df -BG --output=avail "$HOME" | tail -1 | tr -dc 0-9)
echo "free disk: ${free_gb} GB (need ${MIN_FREE_GB})"
if [ "$free_gb" -lt "$MIN_FREE_GB" ]; then echo "not enough disk, stop"; exit 1; fi

if [ "${SKIP_RECORD:-0}" != 1 ]; then
  step "1/4 record C2 collection scenes"
  DETECT=false OUT="$OUT" scripts/record_batch.sh $SCENES
  ls -d "$OUT"/2* 2>/dev/null | sed 's/^/  bag: /'
fi

step "2/4 stop CARLA"
pkill -f CarlaUE4 && sleep 15 || echo "CARLA not running"
nvidia-smi --query-gpu=memory.used,memory.total --format=csv,noheader || true

step "3/4 export labels"
BAGS=$(ls -d "$HOME"/pp_bags/*_collect 2>/dev/null)
echo "collection folders:"; echo "$BAGS" | sed 's/^/  /'
[ -n "$BAGS" ] || { echo "no *_collect folders"; exit 1; }
rm -rf "$DS"
python3 scripts/export_yolo_labels.py $BAGS --out "$DS" --coco-ids --min-contrast 8 --fill mean \
  --every 5 --neg-every 20 --val $VAL --preview 20 || { echo "export failed"; exit 1; }
grep -E "train|val|images|boxes" "$DS/export_meta.yaml" | head -20 || true

step "4/4 train"
cd /tmp  # ultralytics writes runs/ under the cwd otherwise
yolo detect train data="$DS/data.yaml" model="$MODEL" imgsz=1280 epochs="$EPOCHS" freeze=10 \
  optimizer=AdamW lr0=0.001 batch=-1 project="$HOME/pp_runs" name="$RUN" exist_ok=True \
  || { echo "training failed"; exit 1; }

step "done: weights $HOME/pp_runs/$RUN/weights/best.pt"
tail -3 "$HOME/pp_runs/$RUN/results.csv" 2>/dev/null || true
