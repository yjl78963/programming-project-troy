#!/usr/bin/env python3
"""Extract the five real recordings read-only, then run Fusion/AEB before LiDAR.

Use run_shared_recordings.sh from a built ROS2 Humble checkout. All outputs are
new files. Original archives, credentials and other repository changes are untouched.
"""
import argparse,hashlib,json,subprocess,sys,tarfile
from pathlib import Path

CASES=[
 ('latest_aeb','share_20261111_rec.tar','closed_s2_d14_aeb_rec_det','aeb','S2_14m',1008255,1008270),
 ('aeb_audit','share_20261110_aeb_audit.tar','closed_s2_d14_aeb_audit_det','aeb','S2_14m',273054,273070),
 ('old_s3','share_20261110_lidar.tar','closed_s3_prop_lidar_det','lidar','S3',None,None),
 ('latest_s3','share_20261111_rec.tar','closed_s3_prop_rec_det','lidar','S3',None,None),
 ('latest_proposed14','share_20261111_rec.tar','closed_s2_d14_prop_rec_det','lidar','S2_14m',None,None)]

def extract(drive,scratch):
    manifest=[]
    for archive in sorted({x[1] for x in CASES}):
        source=drive/'pp_runs/integ'/archive
        if not source.is_file():raise ValueError('ARCHIVE_MISSING:'+str(source))
        wanted={x[2] for x in CASES if x[1]==archive}
        with tarfile.open(source,'r:*') as tf:
            for m in tf:
                parts=Path(m.name).parts
                if not m.isfile() or not parts or parts[0] not in wanted:continue
                if Path(m.name).suffix not in ('.mcap','.yaml'):continue
                target=scratch/archive/m.name
                if '..' in parts or Path(m.name).is_absolute() or not target.resolve().is_relative_to(scratch.resolve()):raise ValueError('UNSAFE_MEMBER')
                target.parent.mkdir(parents=True,exist_ok=True)
                h=hashlib.sha256()
                # Exclusive creation makes accidental overwrite impossible.
                with tf.extractfile(m) as src,target.open('xb') as out:
                    for data in iter(lambda:src.read(8*1024**2),b''):h.update(data);out.write(data)
                manifest.append(dict(archive=str(source),member=m.name,bytes=m.size,sha256=h.hexdigest()))
    (scratch/'input_manifest.json').write_text(json.dumps(manifest,indent=2))

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--drive-root',type=Path,required=True);p.add_argument('--scratch-root',type=Path,required=True)
    p.add_argument('--output-root',type=Path,required=True);a=p.parse_args()
    a.scratch_root.mkdir(parents=True,exist_ok=False);a.output_root.mkdir(parents=True,exist_ok=False)
    extract(a.drive_root,a.scratch_root)
    context=a.drive_root/'pp_bags/20261105_handoff/20261105_S2_d25m_vp2_seed1'
    rows=[]
    for name,archive,bag,mode,scenario,start,end in CASES:
        command=[sys.executable,'-u',str(Path(__file__).with_name('replay_recorded_release.py')),
            '--bag',str(a.scratch_root/archive/bag),'--mode',mode,'--scenario',scenario,
            '--source-label',archive+'/'+bag,'--context-bag',str(context),'--clock-from-ego',
            '--output-root',str(a.output_root/name)]
        if start is not None:command+=['--start-tick',str(start),'--end-tick',str(end)]
        with (a.output_root/(name+'.log')).open('w') as log:run=subprocess.run(command,stdout=log,stderr=subprocess.STDOUT)
        summary=a.output_root/name/'summary.json';result=json.loads(summary.read_text())
        rows.append(dict(name=name,archive=str(a.drive_root/'pp_runs/integ'/archive),member_directory=bag,
            command=command,exit_code=run.returncode,status=result['status'],summary=str(summary)))
        (a.output_root/'runs.json').write_text(json.dumps(rows,indent=2))
        print(name,result['status'],summary,flush=True)
    return 1 if any(r['status']=='failed' for r in rows) else 2 if any(r['status']=='inconclusive' for r in rows) else 0
if __name__=='__main__':raise SystemExit(main())
