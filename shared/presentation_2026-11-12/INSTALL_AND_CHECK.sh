#!/usr/bin/env bash
# Run in the existing, already built full integration workspace.
set -e
set -o pipefail
cd "${INTEGRATION_WORKSPACE:-$HOME/pp_integ}"
trial_rev=4bd1995bab3876cacdfa900346823d64dbd128b1
git fetch origin "$trial_rev"
trial_installer=$(mktemp /tmp/pp_grace_integration.XXXXXX.sh)
git show "${trial_rev}:scripts/install_presentation_trials.sh" > "$trial_installer"
bash "$trial_installer" "$trial_rev"
P0_PYTHON="${P0_PYTHON:-/usr/bin/python3}" \
  RESPONSE_GRACE_OUTPUT_ROOT="${RESPONSE_GRACE_OUTPUT_ROOT:-$HOME/pp_notes/response_grace_integration}" \
  bash scripts/run_supervisor_response_grace_checks.sh
