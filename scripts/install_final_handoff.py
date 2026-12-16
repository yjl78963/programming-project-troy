#!/usr/bin/env python3
"""Restore a final handoff into a NEW workspace; no network or existing-workspace edits."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess

def install(package,workspace,build=False):
    package=Path(package).resolve();workspace=Path(workspace).expanduser().resolve()
    if workspace.exists():raise ValueError('WORKSPACE_EXISTS_CHOOSE_NEW_DIRECTORY')
    manifest=json.loads((package/'SOURCE_MANIFEST.json').read_text())
    subprocess.run(['git','clone','--branch',manifest['branch'],str(package/'source.bundle'),str(workspace)],check=True)
    patch=package/'working-tree.patch'
    subprocess.run(['git','apply','--check',str(patch)],cwd=workspace,check=True)
    subprocess.run(['git','apply',str(patch)],cwd=workspace,check=True)
    shutil.copytree(package/'overlay',workspace,dirs_exist_ok=True)
    for name,digest in manifest['source_sha256'].items():
        file=(workspace/name).resolve()
        if not file.is_relative_to(workspace) or hashlib.sha256(file.read_bytes()).hexdigest()!=digest:
            raise ValueError('SOURCE_CHECKSUM_MISMATCH:'+name)
    if build:
        subprocess.run(['bash','-lc','source /opt/ros/humble/setup.bash && colcon build --symlink-install'],
                       cwd=workspace,check=True)
    return dict(status='installed',workspace=str(workspace),verified_files=len(manifest['source_sha256']),built=build)

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--workspace',type=Path,required=True)
    p.add_argument('--build',action='store_true');a=p.parse_args()
    print(json.dumps(install(Path(__file__).resolve().parent,a.workspace,a.build),indent=2))
    return 0

if __name__=='__main__':raise SystemExit(main())
