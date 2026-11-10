#!/usr/bin/env bash
# Run in the existing, already built full integration workspace.
set -e
set -o pipefail
cd "${INTEGRATION_WORKSPACE:-$HOME/pp_integ}"
trial_rev=37bd81f0e9dc990cfe8dee14b7d059cad0ca3760
git fetch origin "$trial_rev"
trial_installer=$(mktemp /tmp/pp_grace_integration.XXXXXX.sh)
git show "${trial_rev}:scripts/install_presentation_trials.sh" > "$trial_installer"
bash "$trial_installer" "$trial_rev"
P0_PYTHON="${P0_PYTHON:-/usr/bin/python3}" \
  OCCLUSION_OUTPUT_ROOT="${OCCLUSION_OUTPUT_ROOT:-$HOME/pp_notes/occlusion_trials_integration}" \
  bash scripts/run_occlusion_trials_checks.sh
