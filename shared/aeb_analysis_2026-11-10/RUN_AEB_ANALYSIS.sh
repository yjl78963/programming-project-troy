#!/usr/bin/env bash
# Copy pinned analysis tools into a new folder. No checkout/build or vehicle node.
set -e
set -o pipefail
if [[ $# -lt 2 || ${1:-} == --help ]]; then
  printf '사용법: bash RUN_AEB_ANALYSIS.sh audit|export /실제/bag경로 [분석 옵션]\n'
  printf '환경: AEB_AUDIT_WORKSPACE=기존_저장소, P0_PYTHON=기존_ROS_Python\n'
  exit 2
fi
audit_mode=$1; audit_input=$2; shift 2
if [[ $audit_mode != audit && $audit_mode != export ]]; then printf 'audit 또는 export를 지정하세요.\n' >&2; exit 2; fi
for audit_arg in "$@"; do
  if [[ $audit_arg == --bag || $audit_arg == --bag=* ]]; then printf 'bag 경로는 두 번째 인자로만 지정하세요.\n' >&2; exit 2; fi
done
audit_workspace="${AEB_AUDIT_WORKSPACE:-$HOME/programming-project-troy}"
if [[ -n ${P0_PYTHON:-} ]]; then audit_python=$P0_PYTHON
elif [[ -x $HOME/pp_venvs/detector_cpu/bin/python ]]; then audit_python="$HOME/pp_venvs/detector_cpu/bin/python"
else audit_python=/usr/bin/python3
fi
if [[ ! -x $audit_python ]]; then printf 'P0_PYTHON 실행 경로를 확인하세요.\n' >&2; exit 2; fi
audit_bag=$("$audit_python" - "$audit_input" <<'INPUT_PATH'
from pathlib import Path
import sys
p=Path(sys.argv[1]).expanduser().resolve(strict=True)
if p.is_file() and p.suffix not in ('.db3','.mcap'):
    raise SystemExit('압축을 풀고 metadata.yaml이 있는 bag 폴더 또는 db3/mcap 파일을 지정하세요.')
print(p)
INPUT_PATH
)
if [[ -f /opt/ros/humble/setup.bash ]]; then source /opt/ros/humble/setup.bash; fi
if [[ $audit_mode == audit ]]; then
  if [[ ! -f $audit_workspace/install/setup.bash ]]; then printf '기존 ROS install/setup.bash를 찾을 수 없습니다. AEB_AUDIT_WORKSPACE를 확인하세요.\n' >&2; exit 2; fi
  source "$audit_workspace/install/setup.bash"
fi
audit_revision=42f5b1c9eee3809de8b330e45f614a5405162398
if ! git -C "$audit_workspace" cat-file -e "${audit_revision}^{commit}" 2>/dev/null; then
  git -C "$audit_workspace" fetch origin "$audit_revision"
fi
audit_cache="${AEB_AUDIT_TOOLS_ROOT:-$HOME/pp_notes/aeb_analysis_tools}"
mkdir -p "$audit_cache"
audit_tools=$(mktemp -d "$audit_cache/run.XXXXXX")
mkdir "$audit_tools/pp_safety"
touch "$audit_tools/pp_safety/__init__.py"
git -C "$audit_workspace" show "${audit_revision}:scripts/audit_aeb_attitude.py" > "$audit_tools/audit_aeb_attitude.py"
git -C "$audit_workspace" show "${audit_revision}:scripts/export_aeb_audit_input.py" > "$audit_tools/export_aeb_audit_input.py"
git -C "$audit_workspace" show "${audit_revision}:src/pp_safety/pp_safety/aeb_attitude_audit.py" > "$audit_tools/pp_safety/aeb_attitude_audit.py"
"$audit_python" - "$audit_tools" <<'VERIFY_TOOLS'
from pathlib import Path
import hashlib,json,sys
expected={'audit_aeb_attitude.py': '61d9d5aa76bef2ac7572ab43f54cde9cf4db6855a0f5215edaef7857b33a7a91', 'export_aeb_audit_input.py': '609f6cb0fe5d9d04a12a574645064418388351c038e0a2fe33d01ef988cce833', 'pp_safety/aeb_attitude_audit.py': 'dae80a621f0fb0c93c2a651e624aa292ab10d3c554eed7f78358150f07400473'}
root=Path(sys.argv[1])
for name,digest in expected.items():
    if hashlib.sha256((root/name).read_bytes()).hexdigest()!=digest:raise SystemExit('분석 도구 해시 불일치: '+name)
(root/'tool_manifest.json').write_text(json.dumps(dict(revision='42f5b1c9eee3809de8b330e45f614a5405162398',files_sha256=expected),indent=2)+'\n')
VERIFY_TOOLS
export PYTHONPATH="$audit_tools:${PYTHONPATH:-}"
export PYTHONDONTWRITEBYTECODE=1
if "$audit_python" - "$audit_bag" <<'MCAP_NEEDED'
from pathlib import Path
import sys
p=Path(sys.argv[1]);sys.exit(0 if p.suffix=='.mcap' or (p.is_dir() and next(p.glob('*.mcap'),None)) else 1)
MCAP_NEEDED
then
  if ! "$audit_python" -c 'import importlib.metadata,lz4.frame,zstandard; assert importlib.metadata.version("mcap")=="1.3.1"' 2>/dev/null; then
    if [[ ${AEB_AUDIT_SKIP_PIP:-0} != 1 ]]; then
      "$audit_python" -m pip install --disable-pip-version-check --no-input --target "$audit_tools/python_deps" \
        'mcap==1.3.1' 'lz4==4.4.5' 'zstandard==0.25.0'
      export PYTHONPATH="$audit_tools/python_deps:$PYTHONPATH"
    fi
  fi
fi
printf 'AUDIT_TOOLS_DIR=%s\nAUDIT_SOURCE=%s\n' "$audit_tools" "$audit_bag"
if [[ $audit_mode == export ]]; then
  "$audit_python" "$audit_tools/export_aeb_audit_input.py" --bag "$audit_bag" "$@"
else
  "$audit_python" "$audit_tools/audit_aeb_attitude.py" --bag "$audit_bag" "$@"
fi
