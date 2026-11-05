#!/usr/bin/env bash
# Record several scenarios in one go (bridge + stub + YOLO + GT), with the detection probe.
# CARLA must already be running (Epic for S5). Run from anywhere; uses the repo root.
#
#   scripts/record_batch.sh                                  # default set below -> ~/pp_bags/<today>_epic
#   OUT=~/pp_bags/20261104_epic scripts/record_batch.sh scenarios/s2_parked_crossing.yaml
#   TRIGGER_ADD=0 scripts/record_batch.sh ...                # keep the YAML trigger distances
#   DETECT=false OUT=~/pp_bags/<date>_collect scripts/record_batch.sh scenarios/c1_collect_*.yaml
#                                                            # data collection: no YOLO / probe
#   CONTROLLER=own scripts/record_batch.sh ...               # controller (default lp); a YAML with
#                                                            # route.ego_offset (R1) always uses own
#
# TRIGGER_ADD (default 17 m) is added to every pedestrian trigger_distance so the child is in
# view long enough to measure detection (S2 8 m -> 25 m = the old d25m run; S6 van 12 -> 29,
# bus 16 -> 33, i.e. the same timing shift for every scenario). The modified YAML is stored in
# each bag's meta.yaml; bag names carry the trigger (d25m ...).
# Per run: <OUT>/logs/<bag>.{launch,probe,record}.log; summary table at the end.
set -u
REPO="$(cd "$(dirname "$0")/.." && pwd)"
cd "$REPO"
OUT="${OUT:-$HOME/pp_bags/$(date +%Y%m%d)_epic}"
ADD="${TRIGGER_ADD:-17}"
DETECT="${DETECT:-true}"
CONTROLLER="${CONTROLLER:-lp}"
if [ $# -gt 0 ]; then
  SCENS=("$@")
else
  SCENS=(scenarios/s2_parked_crossing.yaml
         scenarios/s5_night_clear.yaml scenarios/s5_day_rain.yaml scenarios/s5_night_rain.yaml
         scenarios/s6_van.yaml scenarios/s6_bus.yaml)
fi
TMP=/tmp/pp_batch
mkdir -p "$OUT/logs" "$TMP"
echo "out: $OUT   trigger +$ADD m   ${#SCENS[@]} scenario(s)"

names=()
for s in "${SCENS[@]}"; do
  t="$TMP/$(basename "$s")"
  python3 - "$s" "$t" "$ADD" <<'EOF'
import sys, yaml
src, dst, add = sys.argv[1], sys.argv[2], float(sys.argv[3])
d = yaml.safe_load(open(src))
p = d.get('pedestrian') or {}
if p and add:
    p['trigger_distance'] = float(p['trigger_distance']) + add
yaml.safe_dump(d, open(dst, 'w'), sort_keys=False)
EOF
  # bag name exactly as record_bag.py builds it
  name=$(python3 - "$t" <<'EOF'
import datetime, sys, yaml
s = yaml.safe_load(open(sys.argv[1])); p = s.get('pedestrian') or {}
c = f'd{p["trigger_distance"]:g}m_vp{p["speed"]:g}' if p and p.get('enabled', True) else 'noped'
for f in s.get('faults') or []: c += f'_{f["id"]}'
if s.get('variant'): c = f'{s["variant"]}_{c}'
print(f'{datetime.date.today():%Y%m%d}_{s["id"]}_{c}_seed{s.get("seed", 0)}')
EOF
)
  echo; echo "=== $name ($s) ==="
  if [ -e "$OUT/$name" ]; then echo "  exists, skipped (delete it to re-record)"; continue; fi
  L="$OUT/logs/$name"
  setsid python3 scripts/record_bag.py --scenario "$t" --out "$OUT" --all > "$L.record.log" 2>&1 &
  REC=$!
  PROBE=""
  if [ "$DETECT" = true ] && grep -q "^pedestrian:" "$t"; then
    setsid python3 scripts/probe_detection.py > "$L.probe.log" 2>&1 &
    PROBE=$!
  fi
  sleep 3
  if ! kill -0 "$REC" 2>/dev/null; then
    echo "  recorder failed:"; cat "$L.record.log"; [ -n "$PROBE" ] && kill -INT -- -"$PROBE"; exit 1
  fi
  ctl="$CONTROLLER"
  grep -qE "^\s*ego_offset:\s*[-0-9.]*[1-9]" "$t" && ctl=own   # offset driving line needs own
  ros2 launch pp_bringup s2.launch.py scenario:="$t" detection:="$DETECT" gt:=true controller:="$ctl" \
    > "$L.launch.log" 2>&1
  grep -E "\[event\]|traffic|route [0-9]|clearance|controller:|max_ticks|WARN|ERROR|Fatal|died" "$L.launch.log" | sed 's/^.*\]: /  /' \
    | grep -v "sensor timeout" | head -20
  sleep 1
  [ -n "$PROBE" ] && kill -INT -- -"$PROBE" 2>/dev/null
  kill -INT -- -"$REC" 2>/dev/null
  wait $PROBE "$REC" 2>/dev/null
  names+=("$name")
done

echo; echo "===== summary ($OUT) ====="
printf '%-48s %s\n' bag "recall (visible, <=30 m) | first detection | background FP"
for n in "${names[@]}"; do
  P="$OUT/logs/$n.probe.log"
  [ -f "$P" ] || { printf '%-48s %s\n' "$n" "(no probe)"; continue; }
  r=$(grep -o "recall (visible.*%" "$P" | sed 's/recall (visible, <= 30 m): //')
  f=$(grep -o "first detection while visible: .*" "$P" | sed 's/first detection while visible: //')
  b=$(grep -o "background: [0-9]*" "$P")
  printf '%-48s %s | %s | %s\n' "$n" "${r:-n/a}" "${f:-none}" "${b:-n/a}"
done
