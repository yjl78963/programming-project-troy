#!/usr/bin/env python3
"""Audit received light captures without treating them as sensor-bag replay."""
import argparse
from collections import Counter
import json
from pathlib import Path
from final_scenario_review import load_capture, review_capture
from final_validation_core import sha
from analyze_pipeline_timing import stats


def analyze_capture(folder):
    manifest, summary, scenario, rows, events = load_capture(folder)
    bridge = folder/'bridge_evaluation.jsonl'
    if sha(bridge) != manifest.get('bridge_receipt_sha256'):
        raise ValueError('BRIDGE_HASH_MISMATCH')
    diagnostic = lambda row, topic: json.loads(row['diagnostic_values_json']).get(topic,[{}])[0].get('values',{})
    selected = ('tick','stamp_ns','route_s','speed','source','emergency','brake','risk_reason',
                'risk_decision','risk_status','risk_emergency','fusion_status','zone_reason','response_grace')
    peaks = sorted(rows,key=lambda r:float(r.get('perception_judgment_ns') or 0),reverse=True)[:5]
    churn=[];previous=None
    for r in rows:
        risk=diagnostic(r,'/planning/risk_status')
        now=(r.get('object_track_ids'),risk.get('held_track_ids'),risk.get('released_track_ids'))
        if now!=previous:
            churn.append(dict(tick=r['tick'],stamp_ns=r['stamp_ns'],objects=now[0],held=now[1],released=now[2],
                reason=r.get('risk_reason'),tracks=diagnostic(r,'/perception/fusion_status').get('tracks'),
                release_evidence=risk.get('release_evidence')))
        previous=now
    long=[r for r in rows if float(r.get('perception_judgment_ns') or 0)>800_000_000]
    zone=[float(v['processing_ms']) for r in rows
          if (v:=diagnostic(r,'/planning/occluder_status')).get('processing_ms') not in (None,'None','')]
    return dict(capture=str(folder),run_id=manifest['run_id'],source_head=manifest['head'],
        source_sha256=manifest.get('source_sha256'),scenario_sha256=manifest['scenario_sha256'],
        capture_settings=manifest.get('capture_settings'),hashes_verified=True,raw_sensor_bag_replayed=False,
        review=review_capture(folder),identity_changes=churn,
        emergency_rows=[{k:r.get(k) for k in selected} for r in rows if r['emergency'] is True],
        actual_brake_one_ticks=[r['tick'] for r in rows if r['brake']==1.],
        long_latency=dict(over_800ms=len(long),risk_status=Counter(r.get('risk_status') for r in long),
            fusion_status=Counter(r.get('fusion_status') for r in long),
            zone_compute_ms=stats(zone),peaks=[dict(values={k:r.get(k) for k in selected},
                perception_judgment_ms=float(r['perception_judgment_ns'])/1e6,
                diagnostic_values=json.loads(r['diagnostic_values_json'])) for r in peaks]),
        summary={k:summary.get(k) for k in ('route_finished','collision_observed','minimum_stop_front_clearance_m',
            'bridge_cycle_mean_ms','bridge_cycle_p95_ms','perception_judgment_p95_ms','perception_judgment_max_ms')},
        header_period_ms=stats([(b['stamp_ns']-a['stamp_ns'])/1e6 for a,b in zip(rows,rows[1:])]))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    captures=[analyze_capture(f.parent) for f in sorted(a.root.glob('*/*/capture.json'))]
    a.output.mkdir(parents=True)
    for index,capture in enumerate(captures):
        (a.output/f'capture_{index:02d}.json').write_text(json.dumps(capture,ensure_ascii=False,indent=2)+'\n')
    result=dict(captures=len(captures),scope='Hash-checked light CSV/events/bridge receipts, not raw sensors or new CARLA runs',
        cases=[{k:r[k] for k in ('capture','run_id','source_head','capture_settings','summary')} for r in captures])
    (a.output/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print('RECEIVED_CAPTURES',len(captures))
