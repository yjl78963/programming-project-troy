#!/usr/bin/env python3
"""Summarize supplied exported records. Never labels them sensor replay or new driving."""
import argparse,csv,hashlib,json,math,statistics
from pathlib import Path

def stats(values):
    x=sorted(values)
    if not x:return None
    return dict(count=len(x),mean=statistics.mean(x),p50=statistics.median(x),
        p95=x[math.ceil(len(x)*.95)-1],maximum=x[-1],over50_fraction=sum(v>50 for v in x)/len(x))

def analyze(root):
    runs=[]
    for p in sorted(root.glob('rules*/**/evaluation/ticks.csv')):
        rows=list(csv.DictReader(p.open()));missing=[];groups=[];last=None;basis={};holds=set()
        for row in rows:
            t=int(row['tick'])
            if row.get('risk_request_count')=='0' or row.get('risk_status','').startswith(('NO_REQUEST','SUPERSEDED')):
                missing.append(t)
                if last is None or t!=last+1:groups.append([])
                groups[-1].append(t);last=t
            for item in json.loads(row.get('diagnostic_values_json') or '{}').get('/planning/risk_status',[]):
                v=item['values'];holds.add(v.get('held_track_ids',''))
                for detail in json.loads(v.get('release_evidence','{}')).values():
                    b=detail['basis'];basis[b]=basis.get(b,0)+1
        capture=p.parents[1]/'capture.json'
        runs.append(dict(path=str(p.relative_to(root)),sha256=hashlib.sha256(p.read_bytes()).hexdigest(),
            capture_head=json.loads(capture.read_text()).get('head') if capture.exists() else None,
            rows=len(rows),missing_count=len(missing),missing_groups=[dict(start=g[0],end=g[-1],count=len(g)) for g in groups],
            perception_judgment_ms=stats([float(r['perception_judgment_ns'])/1e6 for r in rows if r.get('perception_judgment_ns')]),
            bridge_cycle_ms=stats([float(r['processing_ns'])/1e6 for r in rows if r.get('processing_ns')]),
            pedestrian_hold_sets=sorted(holds),release_basis_counts=basis,
            last=dict(tick=rows[-1]['tick'],route_s=rows[-1]['route_s'],reason=rows[-1].get('risk_reason'))))
    return dict(source='shared exported CSV and diagnostics',raw_sensor_replayed=False,new_CARLA_runs=0,runs=runs)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text(json.dumps(analyze(a.root),indent=2)+'\n')
