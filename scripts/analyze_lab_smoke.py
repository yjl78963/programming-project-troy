#!/usr/bin/env python3
"""Integrity-checked recorded timelines. Summary CSV evidence is not raw sensor replay."""
import argparse
import json
from pathlib import Path
from final_scenario_review import load_capture
from analyze_s3_motion import boolean


def analyze(capture, evaluation=None):
    manifest, summary, scenario, rows, events = load_capture(capture, evaluation)
    triggers = [e for e in events['events'] if e['event']=='pedestrian_trigger']
    collisions = [e for e in events['events'] if e['event']=='collision']
    emergency = [i for i,r in enumerate(rows) if r['emergency'] is True]
    centers = sorted(set(emergency+[i for i,r in enumerate(rows)
        if any(e['tick']==r['tick'] for e in triggers+collisions)
        or 'INPUT_MISSING_GRACE:risk' in str(r.get('response_grace',''))]))
    selected = sorted({j for i in centers for j in range(max(0,i-5),min(len(rows),i+6))})
    fields = ('tick','stamp_ns','route_s','speed','target_speed','emergency','source','brake',
        'risk_emergency','risk_reason','risk_decision','zone_reason','zone_candidates_json',
        'fusion_status','risk_status','occluder_status','mode_reason','response_grace',
        'front_clearance_m','perception_judgment_ns','diagnostic_values_json')
    return dict(source_head=manifest['head'],run_id=manifest['run_id'],
        scenario_sha256=manifest['scenario_sha256'],capture_settings=manifest.get('capture_settings'),
        scenario_id=scenario['id'],route_finished=summary.get('route_finished'),
        emergency_ticks=[rows[i]['tick'] for i in emergency],
        risk_requested_emergency_ticks=[r['tick'] for r in rows if boolean(r.get('risk_emergency')) is True],
        brake_one_ticks=[r['tick'] for r in rows if r['brake']==1.],
        pedestrian_triggers=triggers,collisions=collisions,
        timeline=[{k:rows[i].get(k) for k in fields} for i in selected],
        evidence_scope='Hash-checked exported evaluation and capture manifest. Same-tick status alignment does not establish wall-clock request order. Raw cloud/TF and original publication/receipt timing are needed for candidate rejection and first-request attribution. No CARLA replay performed.')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True)
    p.add_argument('--evaluation',type=Path)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    with a.output.open('x') as stream:json.dump(analyze(a.capture,a.evaluation),stream,ensure_ascii=False,indent=2)
