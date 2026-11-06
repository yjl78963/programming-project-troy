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
#   CARLA_RESTART=town CARLA_QUALITY=Epic scripts/record_batch.sh ...
#                                                            # the script starts CARLA itself and
#                                                            # restarts it whenever the town changes
#
# CARLA_RESTART (default off = use the CARLA you started yourself):
#   town    (re)start CARLA before the first scenario, then again before a scenario whose town differs
#           from the previous one (11/06: Town02 <-> Town01 load_world crashed CARLA twice,
#           fresh CARLA -> any town was fine)
#   always  restart before every scenario
#   CARLA_QUALITY Low|Epic (default Low; evaluation runs = Epic), CARLA_ROOT (default ~/carla).
#   CARLA started by this script is killed at the end unless CARLA_KEEP=1. Its output goes to
#   <OUT>/logs/carla_<bag>.log.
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
RESTART="${CARLA_RESTART:-}"
QUALITY="${CARLA_QUALITY:-Low}"
CARLA_ROOT="${CARLA_ROOT:-$HOME/carla}"
CARLA_KEEP="${CARLA_KEEP:-0}"
case "$RESTART" in ""|0|off|town|always) ;; *) echo "CARLA_RESTART must be town|always (got $RESTART)"; exit 1;; esac
[ "$RESTART" = 0 ] || [ "$RESTART" = off ] && RESTART=""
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
[ -n "$RESTART" ] && echo "CARLA: restart=$RESTART  quality=$QUALITY  root=$CARLA_ROOT"

carla_up() {  # CARLA RPC port listening
  if command -v ss > /dev/null; then ss -ltn | grep -q ':2000 '
  else (exec 3<> /dev/tcp/127.0.0.1/2000) 2> /dev/null; fi
}
carla_stop() {
  pkill -9 -f CarlaUE4 2>/dev/null
  for _ in $(seq 20); do carla_up || break; sleep 1; done
  sleep 2
}
# start CARLA (retry: it sometimes dies with signal 11 right at start, 11/06)
carla_start() {  # $1 = log file
  local try
  for try in 1 2 3; do
    echo "  CARLA start ($QUALITY, try $try) ..."
    ( cd "$CARLA_ROOT" && setsid ./CarlaUE4.sh -RenderOffScreen -prefernvidia \
        -quality-level="$QUALITY" >> "$1" 2>&1 & )
    for _ in $(seq 60); do
      sleep 1
      if carla_up; then sleep 8; carla_up && pgrep -f CarlaUE4-Linux > /dev/null && return 0; fi
      pgrep -f CarlaUE4 > /dev/null || break   # died
    done
    echo "  CARLA did not come up (see $1)"; carla_stop
  done
  echo "  CARLA failed to start 3 times, giving up"; exit 1
}
STARTED=0
LAST_TOWN=""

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
  if [ -n "$RESTART" ]; then
    town=$(python3 -c "import sys, yaml; print(yaml.safe_load(open(sys.argv[1])).get('town', ''))" "$t")
    # first scenario: always a fresh CARLA (guarantees CARLA_QUALITY even if one is already running)
    if [ "$STARTED" = 0 ] || ! carla_up || [ "$RESTART" = always ] || [ "$town" != "$LAST_TOWN" ]; then
      carla_up && { echo "  CARLA restart (town ${LAST_TOWN:-?} -> $town)"; carla_stop; }
      carla_start "$OUT/logs/carla_$name.log"
      STARTED=1
    fi
    LAST_TOWN="$town"
  fi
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

if [ "$STARTED" = 1 ] && [ "$CARLA_KEEP" != 1 ]; then echo; echo "CARLA stopped (CARLA_KEEP=1 keeps it)"; carla_stop; fi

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
