#!/usr/bin/env bash
set -u
set -o pipefail

repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd) || exit 1
cd "$repo_dir" || exit 1
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day5}"
mkdir -p "$notes_dir" || exit 1
log_file=$(mktemp "$notes_dir/risk_integration.XXXXXX.log") || exit 1

/usr/bin/python3 - <<'PY' 2>&1 | tee "$log_file"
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
):
    suite.addTests(unittest.TestLoader().discover(path, pattern=pattern))
count = suite.countTestCases()
print(f'COLLECTED_TESTS={count} (expected 160)', flush=True)
result = unittest.TextTestRunner(verbosity=2).run(suite)
passed = count == 160 and result.wasSuccessful() and not result.skipped
print('RISK_INTEGRATION_CHECK_PASS' if passed else 'RISK_INTEGRATION_CHECK_FAIL', flush=True)
raise SystemExit(0 if passed else 1)
PY
statuses=("${PIPESTATUS[@]}")
printf '검사 로그: %s\n' "$log_file"
if (( statuses[0] != 0 || statuses[1] != 0 )); then
    exit 1
fi
