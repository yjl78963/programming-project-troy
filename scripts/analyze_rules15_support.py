#!/usr/bin/env python3
"""Compare received audit summaries/capture provenance. Never claims raw replay or clearance."""
import argparse
from collections import Counter
import csv
import hashlib
import json
from pathlib import Path


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def run(audit_root,capture_root,output):
    if output.exists():raise ValueError('OUTPUT_EXISTS')
    if output.resolve().is_relative_to(audit_root.resolve()) or output.resolve().is_relative_to(capture_root.resolve()):
        raise ValueError('OUTPUT_MUST_BE_SEPARATE')
    output.mkdir(parents=True);rows=[];cases={}
    for path in sorted(audit_root.glob('*/summary.json')):
        summary=json.loads(path.read_text());case=path.parent.name
        if summary.get('schema')!='troy.raw.support.audit.v1':raise ValueError('AUDIT_SCHEMA')
        cases[case]=dict(summary_sha256=sha(path),capture_head=summary['capture_head'],
            bag_sha256=summary['bag_sha256'],model_sha256=summary['capture_model_sha256'],
            frames=len(summary['frames']),conditional_assumptions=summary['assumptions'])
        for frame in summary['frames']:
            geometry=frame.get('geometry',{})
            for box in geometry.get('boxes',[]):
                bbox=box['bbox'];clusters=box['clusters'];estimate=box['estimate']
                rows.append(dict(case=case,tick=frame['tick'],stamp_ns=frame['stamp_ns'],
                    detection_index=box['index'],score=bbox['score'],xmin=bbox['xmin'],ymin=bbox['ymin'],
                    xmax=bbox['xmax'],ymax=bbox['ymax'],width=bbox['xmax']-bbox['xmin'],height=bbox['ymax']-bbox['ymin'],
                    image_clipped=bbox['xmin']<=0 or bbox['xmax']>=geometry['camera']['width'] or bbox['ymax']>=geometry['camera']['height'],
                    exclusive_points=box['exclusive_points'],shared_points=box['shared_points'],
                    cluster_count=len(clusters),eligible_depth_clusters=sum(c['meets_min_points'] for c in clusters),
                    depth_min=min((c['minimum'] for c in clusters),default=None),
                    depth_max=max((c['maximum'] for c in clusters),default=None),
                    lidar_depth=estimate['depth_optical'],conditional_ground_depth=box['ground_ray']['ground_depth_optical'],
                    depth_residual=box['depth_residual'],quality=box['reason'],
                    support_surface='UNCONFIRMED: person/bus/background requires continuous raw evidence',
                    metric_bound_verified=False,online_policy_run=False,raw_sensor_replay=False))
    for path in sorted(capture_root.glob('*/capture.json')):
        capture=json.loads(path.read_text());case=path.parent.name
        settings=capture['capture_settings'];record=capture['record_command']
        cases.setdefault(case,{})['rules15_capture']=dict(capture_sha256=sha(path),head=capture['head'],
            scenario_sha256=capture['scenario_sha256'],bag_sha256=capture['bag_sha256'],
            model_sha256=capture['model_sha256'],settings=settings,
            rule_detections_requested_in_recording='/perception/rule_detections' in record,
            fusion_parameter_dump_available=(path.parent/'fusion_tracker.yaml').exists(),
            node_timing_enabled=capture['pipeline_timing']['enabled'])
    result=dict(schema='troy.rules15.received-analysis.v1',scope='received audit snapshots and capture provenance only',
        cases=cases,box_samples=len(rows),quality_counts=dict(Counter(r['quality'] for r in rows)),
        raw_sensor_replay_runs=0,new_CARLA_runs=0,online_policy_runs=0,scenario_passed=None,
        S6_regression='UNDETERMINED: no same-input before/after execution; S6 raw support samples unavailable',
        metric_bound_contract_available=False,
        key_limit='Conditional ground-ray residuals and support clusters do not identify a safe off-path object.')
    (output/'received_analysis.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    with (output/'support_samples.csv').open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]) if rows else ['case'],lineterminator='\n');writer.writeheader();writer.writerows(rows)
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--audit-root',type=Path,required=True);p.add_argument('--capture-root',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args();r=run(a.audit_root,a.capture_root,a.output)
    print(json.dumps({k:v for k,v in r.items() if k!='cases'},ensure_ascii=False));return 0


if __name__=='__main__':raise SystemExit(main())
