#!/usr/bin/env python3
"""Add pinned control providers to an isolated test clone; never replace different files."""
import json
from pathlib import Path
import subprocess
import sys

PIN = 'c322bd0b8e2c7f63d6dfd0a8f10bc9d1902b1c54'
PATHS = ['src/pp_integration', 'src/pp_bringup/launch/integ.launch.py']


def main():
    if len(sys.argv) != 2:
        raise SystemExit('Usage: python3 materialize_replay_context.py /isolated/test/repo')
    repo = Path(sys.argv[1]).expanduser().resolve()
    if not (repo / '.git').is_dir():
        raise SystemExit('Use an independent test clone with its own .git directory.')
    files = subprocess.check_output(['git', '-C', str(repo), 'ls-tree', '-r', '--name-only',
                                     PIN, '--', *PATHS], text=True).splitlines()
    if not files or not any(x.startswith('src/pp_integration/') for x in files):
        raise SystemExit('Pinned control provider files were not found in Git objects.')
    pending = []
    for name in files:
        path = repo / name
        for ancestor in [path, *path.parents]:
            if ancestor == repo:
                break
            if ancestor.is_symlink():
                raise SystemExit('Refusing symlink path: ' + name)
        data = subprocess.check_output(['git', '-C', str(repo), 'show', PIN + ':' + name])
        if path.exists():
            if not path.is_file() or path.read_bytes() != data:
                raise SystemExit('Existing source differs; no files written: ' + name)
        else:
            pending.append((name, data))
    # All existing paths have been checked before the first write.
    for name, data in pending:
        path = repo / name
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open('xb') as out:
            out.write(data)
    print(json.dumps({'control_pin': PIN, 'created_files': [x[0] for x in pending],
                      'same_existing_files': len(files) - len(pending)}, indent=2))


if __name__ == '__main__':
    main()
