#!/usr/bin/env python3
"""Package the current local branch plus patch/new files; never pushes to GitHub."""
import argparse
import json
from pathlib import Path
import subprocess
import tarfile
import tempfile

from final_validation_core import sha

ROOT=Path(__file__).resolve().parents[1]


def git(*args):
    return subprocess.check_output(['git',*args],cwd=ROOT)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--final',action='store_true',help='Include the single authoritative guide and new-workspace installer')
    a=p.parse_args();output=a.output.expanduser().resolve()
    if output.exists() or output.is_relative_to(ROOT):
        raise ValueError('HANDOFF_OUTPUT_MUST_BE_NEW_AND_OUTSIDE_REPOSITORY')
    output.parent.mkdir(parents=True,exist_ok=True)
    branch=git('branch','--show-current').decode().strip()
    if not branch:
        raise ValueError('HANDOFF_REQUIRES_NAMED_BRANCH')
    tracked=git('ls-files','-z').decode().split('\0')
    untracked=git('ls-files','--others','--exclude-standard','-z').decode().split('\0')
    names=sorted({n for n in tracked+untracked if n and (ROOT/n).is_file()})
    if any('\n' in n or '\\' in n for n in names):
        raise ValueError('UNSUPPORTED_CHECKSUM_FILENAME')
    hashes={n:sha(ROOT/n) for n in names}
    with tempfile.TemporaryDirectory(prefix='troy-handoff-') as temporary:
        temp=Path(temporary)
        subprocess.run(['git','bundle','create',str(temp/'source.bundle'),branch],cwd=ROOT,check=True)
        patch=git('diff','--binary','HEAD','--','.')
        (temp/'working-tree.patch').write_bytes(patch)
        info=dict(schema='troy.final.handoff.v1',base_head=git('rev-parse','HEAD').decode().strip(),
            branch=branch,source_sha256=hashes,uncommitted_overlay=True,
            instruction='Clone source.bundle, apply working-tree.patch, copy overlay, verify source_files.sha256.')
        (temp/'SOURCE_MANIFEST.json').write_text(json.dumps(info,ensure_ascii=False,indent=2)+'\n')
        (temp/'source_files.sha256').write_text(''.join(f'{digest}  {name}\n' for name,digest in hashes.items()))
        with tarfile.open(output,'w:gz') as archive:
            for name in ('source.bundle','working-tree.patch','SOURCE_MANIFEST.json','source_files.sha256'):
                archive.add(temp/name,arcname=name)
            if a.final:
                archive.add(ROOT/'docs/final_handoff_20261209.md',arcname='README.md')
                archive.add(ROOT/'scripts/install_final_handoff.py',arcname='INSTALL.py')
            for name in untracked:
                if name and (ROOT/name).is_file():
                    archive.add(ROOT/name,arcname='overlay/'+name)
    if hashes!={n:sha(ROOT/n) for n in names}:
        output.unlink()
        raise ValueError('SOURCES_CHANGED_DURING_PACKAGING')
    checksum=sha(output)
    output.with_name(output.name+'.sha256').write_text(checksum+'  '+output.name+'\n')
    print(json.dumps(dict(archive=str(output),sha256=checksum,base_head=info['base_head'],
                          branch=branch,source_files=len(hashes)),indent=2))
    return 0


if __name__=='__main__':
    raise SystemExit(main())
