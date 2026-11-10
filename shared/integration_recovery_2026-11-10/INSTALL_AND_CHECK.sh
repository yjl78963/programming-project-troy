#!/usr/bin/env bash
set -e
set -o pipefail
cd "${INTEGRATION_WORKSPACE:-$HOME/pp_integ}"
recovery_rev=490797adc00d41da5b64b7ca03b48ee6fe35d556
git fetch origin "$recovery_rev"
recovery_installer=$(mktemp /tmp/pp_integration_recovery.XXXXXX.sh)
git show "${recovery_rev}:scripts/install_presentation_trials.sh" > "$recovery_installer"
bash "$recovery_installer" "$recovery_rev"
P0_PYTHON="${P0_PYTHON:-/usr/bin/python3}" bash scripts/run_integration_recovery_checks.sh
