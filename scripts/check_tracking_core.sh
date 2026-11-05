#!/usr/bin/env bash
set -u
set -o pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd) || exit 1
cd "$repo_dir" || exit 1
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day6}"
mkdir -p "$notes_dir" || exit 1
log_file=$(mktemp "$notes_dir/tracking.XXXXXX.log") || exit 1

PYTHONDONTWRITEBYTECODE=1 /usr/bin/python3 - "$notes_dir" <<'PY' 2>&1 | tee "$log_file"
from dataclasses import asdict
import json
from pathlib import Path
import sys
import tempfile
import unittest

suite = unittest.TestSuite()
for path, pattern in (
    ('src/pp_planning/test', 'test_supervisor*.py'),
    ('src/pp_safety/test', 'test_health_core.py'),
    ('src/pp_planning/test', 'test_zone_core.py'),
    ('src/pp_planning/test', 'test_occlusion_core.py'),
    ('src/pp_planning/test', 'test_risk_core.py'),
    ('src/pp_planning/test', 'test_pedestrian_core.py'),
    ('src/pp_planning/test', 'test_risk_integration.py'),
    ('src/pp_tracking/test', 'test_fusion_distance_core.py'),
    ('src/pp_tracking/test', 'test_tracking_core.py'),
):
    suite.addTests(unittest.TestLoader().discover(path, pattern=pattern))
count = suite.countTestCases()
print(f'COLLECTED_TESTS={count} (expected 200)', flush=True)
result = unittest.TextTestRunner(verbosity=2).run(suite)
passed = count == 200 and result.wasSuccessful() and not result.skipped
sample = None
if passed:
    from pp_tracking.tracking_core import Tracker
    from test_tracking_core import TrackingTest
    tracker = Tracker(TrackingTest.policy)
    context = dict(frame_id='map', position_reference='bottom_center')
    tracker.update(1, 100_000_000_000, [TrackingTest.obs()], **context)
    demo = tracker.update(2, 100_100_000_000, [TrackingTest.obs(0.2, 0.1)], **context)
    sample = asdict(demo)
    track, = demo.tracks
    vx, vy, vz = track.velocity
    print(f'SYNTHETIC_TRACK_ID={track.track_id}', flush=True)
    print(f'SYNTHETIC_VELOCITY_MAP=({vx:.3f}, {vy:.3f}, {vz:.3f}) m/s', flush=True)
report = dict(scope='Synthetic map-bottom-center tracker; no live sensor or ROS validation',
    status='passed' if passed else 'failed', tests_run=result.testsRun, expected_tests=200,
    failures=[(t.id(), trace) for t, trace in result.failures],
    errors=[(t.id(), trace) for t, trace in result.errors],
    skipped=[(t.id(), reason) for t, reason in result.skipped], synthetic_sample=sample)
with tempfile.NamedTemporaryFile(mode='w', prefix='tracking_', suffix='.json',
        dir=Path(sys.argv[1]), encoding='utf-8', delete=False) as output:
    json.dump(report, output, ensure_ascii=False, indent=2, allow_nan=False)
    output.write('\n')
    report_path = output.name
print(f'RESULT_FILE={report_path}', flush=True)
print('TRACKING_CORE_CHECK_PASS' if passed else 'TRACKING_CORE_CHECK_FAIL', flush=True)
raise SystemExit(0 if passed else 1)
PY
statuses=("${PIPESTATUS[@]}")
printf '검사 로그: %s\n' "$log_file"
if (( statuses[0] != 0 || statuses[1] != 0 )); then
    exit 1
fi
