#!/usr/bin/env bash
set -u
set -o pipefail

repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd) || exit 1
cd "$repo_dir" || exit 1
notes_dir="${PP_NOTES_DIR:-$HOME/pp_notes/day3}"
mkdir -p "$notes_dir" || exit 1
log_file=$(mktemp "$notes_dir/health.XXXXXX.log") || exit 1

/usr/bin/python3 - <<'PY' 2>&1 | tee "$log_file"
import unittest

suite = unittest.TestSuite()
suite.addTests(unittest.TestLoader().discover(
    'src/pp_planning/test', pattern='test_supervisor*.py'))
suite.addTests(unittest.TestLoader().discover(
    'src/pp_safety/test', pattern='test_health_core.py'))
count = suite.countTestCases()
print(f'COLLECTED_TESTS={count} (expected 60)', flush=True)
result = unittest.TextTestRunner(verbosity=2).run(suite)
passed = count == 60 and result.wasSuccessful() and not result.skipped
print('HEALTH_CORE_CHECK_PASS' if passed else 'HEALTH_CORE_CHECK_FAIL', flush=True)
raise SystemExit(0 if passed else 1)
PY
statuses=("${PIPESTATUS[@]}")
printf '검사 로그: %s\n' "$log_file"
if (( statuses[0] != 0 || statuses[1] != 0 )); then
    exit 1
fi
