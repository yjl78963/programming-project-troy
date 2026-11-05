#!/usr/bin/env bash
set -u
set -o pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd) || exit 1
cd "$repo_dir" || exit 1
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day6}"
mkdir -p "$notes_dir" || exit 1
log_file=$(mktemp "$notes_dir/fusion_tracking.XXXXXX.log") || exit 1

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
    ('src/pp_tracking/test', 'test_fusion_tracking_core.py'),
):
    suite.addTests(unittest.TestLoader().discover(path, pattern=pattern))
count = suite.countTestCases()
print(f'COLLECTED_TESTS={count} (expected 220)', flush=True)
result = unittest.TextTestRunner(verbosity=2).run(suite)
passed = count == 220 and result.wasSuccessful() and not result.skipped
sample = None
if passed:
    from test_fusion_tracking_core import FusionTrackingTest
    fixture = FusionTrackingTest('test_distance_position_and_tracking_work_together')
    fixture.setUp()
    fixture.core.update(**fixture.inputs())
    demo = fixture.core.update(**fixture.inputs(2, 10.2))
    sample = asdict(demo)
    track, = demo.tracking.tracks
    xyz = tuple(0.0 if abs(v) < 1e-9 else v for v in track.position)
    vel = tuple(0.0 if abs(v) < 1e-9 else v for v in track.velocity)
    print(f'SYNTHETIC_POSITION_MAP=({xyz[0]:.3f}, {xyz[1]:.3f}, {xyz[2]:.3f}) m', flush=True)
    print(f'SYNTHETIC_VELOCITY_MAP=({vel[0]:.3f}, {vel[1]:.3f}, {vel[2]:.3f}) m/s', flush=True)
report = dict(scope='Synthetic box/ground-model integration; foot evidence is not measured',
    status='passed' if passed else 'failed', tests_run=result.testsRun, expected_tests=220,
    failures=[(t.id(), trace) for t, trace in result.failures],
    errors=[(t.id(), trace) for t, trace in result.errors],
    skipped=[(t.id(), reason) for t, reason in result.skipped], synthetic_sample=sample)
with tempfile.NamedTemporaryFile(mode='w', prefix='fusion_tracking_', suffix='.json',
        dir=Path(sys.argv[1]), encoding='utf-8', delete=False) as output:
    json.dump(report, output, ensure_ascii=False, indent=2, allow_nan=False)
    output.write('\n')
    report_path = output.name
print(f'RESULT_FILE={report_path}', flush=True)
print('FUSION_TRACKING_CORE_CHECK_PASS' if passed else 'FUSION_TRACKING_CORE_CHECK_FAIL', flush=True)
raise SystemExit(0 if passed else 1)
PY
statuses=("${PIPESTATUS[@]}")
printf '검사 로그: %s\n' "$log_file"
if (( statuses[0] != 0 || statuses[1] != 0 )); then
    exit 1
fi
