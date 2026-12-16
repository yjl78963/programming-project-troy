#!/usr/bin/env python3
"""Serial read-only original copy, SHA verification and new conditional-policy replay.

Stop at any new USB/READ error. Recorded C3 detections are reused; original Risk,
objects, targets and GT never enter the online nodes. Exit zero means collection
completed, never scenario acceptance. Keep all partial outputs for resumption.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys

from prepare_uncertainty_replay import prepare
from replay_recorded_recovery import digest
from run_uncertainty_originals import compact, evaluation_boundary
from replay_uncertain_policy import write

ROOT=Path(__file__).resolve().parents[1]
ERROR=re.compile(r'USB disconnect|reset (?:SuperSpeed|high-speed)|uas_eh_|DID_ERROR|DID_NO_CONNECT|I/O error|device offline|data cmplt err',re.I)


def kernel_errors(since):
    log=subprocess.check_output(['journalctl','-k','--since',datetime.fromisoformat(since).strftime('%Y-%m-%d %H:%M:%S UTC'),'--no-pager','-o','short-iso'],text=True)
    return [line for line in log.splitlines() if ERROR.search(line)]


def copy_case(source,destination):
    if destination.exists():raise ValueError('COPY_DESTINATION_EXISTS')
    destination.mkdir(parents=True)
    start=datetime.now(timezone.utc).isoformat()
    record=dict(source=str(source.resolve()),destination=str(destination.resolve()),started_utc=start,complete=False,files=[])
    write(destination/'copy_provenance.json',record)
    capture=json.loads((source/'capture.json').read_text())
    expected=set(capture.get('bag_files_sha256',capture.get('bag_sha256',{})).values())
    for path in sorted(source.glob('*')):
        if path.is_file() and path.suffix in ('.json','.yaml','.txt','.csv') and path.stat().st_size<10_000_000:
            shutil.copyfile(path,destination/path.name)
    (destination/'evaluation').mkdir()
    shutil.copyfile(source/'evaluation/ticks.csv',destination/'evaluation/ticks.csv')
    (destination/'bag').mkdir()
    shutil.copyfile(source/'bag/metadata.yaml',destination/'bag/metadata.yaml')
    for original in sorted((source/'bag').glob('*.mcap')):
        target=destination/'bag'/original.name; h=hashlib.sha256(); total=0
        with original.open('rb') as src,target.open('xb') as dst:
            while data:=src.read(64*1024*1024):
                h.update(data);dst.write(data);total+=len(data)
                errors=kernel_errors(start)
                if errors:
                    record['new_kernel_errors']=errors;write(destination/'copy_provenance.json',record)
                    raise OSError('NEW_USB_OR_READ_ERRORS_STOP_COPY')
        local=digest(target);entry=dict(source=str(original),local=str(target),bytes=total,source_stream_sha256=h.hexdigest(),local_sha256=local)
        record['files'].append(entry);write(destination/'copy_provenance.json',record)
        if h.hexdigest()!=local or local not in expected:raise ValueError('ORIGINAL_COPY_CAPTURE_HASH_MISMATCH')
    if not record['files']:raise ValueError('NO_ORIGINAL_MCAP')
    record.update(complete=True,finished_utc=datetime.now(timezone.utc).isoformat(),new_kernel_errors=kernel_errors(start))
    write(destination/'copy_provenance.json',record)
    if record['new_kernel_errors']:raise OSError('NEW_USB_OR_READ_ERRORS_STOP_REPLAY')


def run(args):
    if args.output.exists():raise ValueError('OUTPUT_EXISTS')
    if args.output.resolve().is_relative_to(args.archive.resolve()):raise ValueError('OUTPUT_INSIDE_ORIGINALS')
    args.output.mkdir(parents=True)
    result=dict(collection_complete=False,scenario_passed=None,new_CARLA_runs=0,original_runtime_verified=False,
        scope='recorded C3, declared ground/default missing runtime, base Risk where rule detections absent',cases={})
    write(args.output/'batch.json',result)
    for name in args.only:
        case=args.output/name;case.mkdir();local=case/'original_copy'
        try:
            copies=dict(item.split('=',1) for item in args.reuse_copy)
            if name in copies:
                local=Path(copies[name]).resolve()
                provenance=json.loads((local/'copy_provenance.json').read_text())
                if not provenance.get('complete'):raise ValueError('COPY_INCOMPLETE')
                capture=json.loads((local/'capture.json').read_text())
                expected=set(capture.get('bag_files_sha256',capture.get('bag_sha256',{})).values())
                files=list((local/'bag').glob('*.mcap'))
                if not files or any(digest(f) not in expected for f in files):raise ValueError('REUSED_COPY_HASH_MISMATCH')
                write(case/'reused_copy.json',dict(path=str(local),provenance_sha256=digest(local/'copy_provenance.json')))
            else:copy_case(args.archive/name,local)
            profile=case/'runtime.json';r=prepare(local,profile,0.)
            for node in ('fusion_tracker','risk_evaluator'):r['nodes'][node]['lidar_continuation_enabled']=True
            r['nodes']['risk_evaluator']['lidar_continuation_crawl_speed']=.5
            write(profile,r)
            capture=json.loads((local/'capture.json').read_text())
            rules='rule_stops:=true' in capture['launch_command']
            boundary=evaluation_boundary(local)
            common=[sys.executable,'-B',str(ROOT/'scripts/replay_uncertain_policy.py'),
                '--bag',str(local/'bag'),'--capture',str(local/'capture.json'),'--runtime',str(profile),
                '--allow-declared-profile','--evaluation-start-tick',str(boundary)]
            if rules:common+=['--base-risk-only']
            variants=[('modified',ROOT)]
            if args.comparison_source:variants.append(('comparison',args.comparison_source))
            entry=dict(evaluation_start_tick=boundary,full_rule_recomputed=False,variants={})
            result['cases'][name]=entry;write(args.output/'batch.json',result)
            for label,source in variants:
                # Older sources do not opt into new parameters; they remain ordinary baseline nodes.
                cmd=common+['--source-root',str(source),'--output',str(case/label)]
                indexes=dict(item.split('=',1) for item in args.reuse_index)
                if name in indexes:cmd+=['--input-index',indexes[name]]
                with (case/(label+'.log')).open('w') as log:proc=subprocess.run(cmd,stdout=log,stderr=subprocess.STDOUT)
                path=case/label/'summary.json'
                if not path.exists():raise RuntimeError('REPLAY_INCOMPLETE:'+label)
                summary=json.loads(path.read_text())
                entry['variants'][label]=dict(exit_code=proc.returncode,command=cmd,summary=compact(summary),
                    safe_move_request_count=len(summary['safe_move_request_ticks']))
                write(args.output/'batch.json',result)
                print(name,label,'move',len(summary['safe_move_request_ticks']),'/',summary['evaluation_ticks'],'exit',proc.returncode,flush=True)
        except Exception as exc:
            result['failure']=dict(case=name,error=repr(exc));write(args.output/'batch.json',result);raise
    result['collection_complete']=True;write(args.output/'batch.json',result)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--archive',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--only',nargs='+',required=True,choices=['s2_norule','s2_rule','lap290_a','lap290_b','s6_rule','lap_kids','lap_props'])
    p.add_argument('--comparison-source',type=Path)
    p.add_argument('--reuse-copy',action='append',default=[],help='CASE=verified existing internal copy')
    p.add_argument('--reuse-index',action='append',default=[],help='CASE=existing immutable hash-bound CDR index')
    run(p.parse_args())
