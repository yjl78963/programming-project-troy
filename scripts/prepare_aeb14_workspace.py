#!/usr/bin/env python3
"""Prepare an isolated fe5c7f7 trial checkout with the pinned c322bd0 CARLA providers."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

CONTROL='c322bd0b8e2c7f63d6dfd0a8f10bc9d1902b1c54'
TRIAL='fe5c7f71044b6075a42b0c3632b164a4b0fbe182'
ROOTS=['src/pp_bridge','src/pp_bringup','src/pp_detection','src/pp_integration']


def prepare(repo,output):
    def git(*args):return subprocess.check_output(['git','-C',str(repo),*args])
    if git('rev-parse','HEAD').decode().strip()!=TRIAL:raise ValueError('USE_A_NEW_CHECKOUT_AT_EXACT_FE5_TRIAL')
    files=git('ls-tree','-r','--name-only',CONTROL,'--',*ROOTS).decode().splitlines();pending=[];manifest={}
    for name in files:
        data=git('show',CONTROL+':'+name);target=repo/name
        if any(p.is_symlink() for p in [target,*target.parents] if p!=repo and repo in p.parents):
            raise ValueError('SYMLINK:'+name)
        if target.exists() and target.read_bytes()!=data:
            old=subprocess.run(['git','-C',str(repo),'show',TRIAL+':'+name],capture_output=True)
            if old.returncode or target.read_bytes()!=old.stdout:raise ValueError('PRESERVE_CUSTOM_CHANGE:'+name)
        manifest[name]=hashlib.sha256(data).hexdigest();pending.append((target,data))
    for target,data in pending:
        target.parent.mkdir(parents=True,exist_ok=True);target.write_bytes(data)
    report=dict(control_commit=CONTROL,trial_commit=TRIAL,control_sources_sha256=manifest,
        note='Isolated combined run tree. fe5 HEAD plus exact control-owned provider files; original development checkout untouched.')
    output.parent.mkdir(parents=True,exist_ok=True);output.write_text(json.dumps(report,indent=2)+'\n')
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--repo',type=Path,required=True);p.add_argument('--manifest',type=Path,required=True)
    a=p.parse_args();r=prepare(a.repo.resolve(),a.manifest.resolve());print('AEB14_WORKSPACE_READY',len(r['control_sources_sha256']))
if __name__=='__main__':main()
