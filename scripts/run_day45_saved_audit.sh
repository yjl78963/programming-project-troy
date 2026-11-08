#!/usr/bin/env bash
set -e
set -o pipefail
cd "$(dirname "$0")/.."
audit_python="$HOME/pp_venvs/detector_cpu/bin/python"
baseline_dir="${1:-$HOME/pp_notes/day44/fusion_clock_qos_uzltc9n_}"
printf 'D44_BASELINE=%s\n' "$baseline_dir"
mkdir -p "$HOME/pp_notes/day45"
log_file=$(mktemp "$HOME/pp_notes/day45/fusion_clock_qos_audit.XXXXXX.log")
printf 'LOG_FILE=%s\n' "$log_file"
"$audit_python" -u scripts/audit_fusion_clock_qos.py \
    --baseline "$baseline_dir" --output-root "$HOME/pp_notes/day45" 2>&1 | tee "$log_file"
report_html=$(sed -n 's/^REPORT_HTML=//p' "$log_file" | tail -n 1)
if [ -n "$report_html" ]; then
    xdg-open "$report_html" >/dev/null 2>&1 || printf '보고서 경로: %s\n' "$report_html"
fi
