#!/usr/bin/env python3
"""Read-only receipt forensics. GT overlap is evaluation only; no driving claim."""
import argparse
from collections import Counter
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
from analyze_pipeline_timing import analyze, stats

ROOT = Path(__file__).resolve().parents[1]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def iou(a, b):
    if not a or not b:
        return 0.
    intersection = max(0., min(a[2], b[2])-max(a[0], b[0]))*max(0., min(a[3], b[3])-max(a[1], b[1]))
    union = (a[2]-a[0])*(a[3]-a[1])+(b[2]-b[0])*(b[3]-b[1])-intersection
    return intersection/union if union > 0 else 0.


def distribution(values):
    result = stats(values)
    if result:
        result.pop('over50_fraction')
        result['minimum'] = min(values)
    return result


def boxes(rows):
    detections, matches, consecutive, previous = [], [], [], None
    empty = missing = 0
    for r in rows:
        current = json.loads(r['predictions_json'] or 'null')
        truth = json.loads(r['ground_truth_json'] or '[]') or []
        # detection_count is ROS message multiplicity, NOT number of boxes.
        if current is None or int(r['detection_count']) != 1:
            missing += 1
            previous = None
            continue
        empty += not current
        for d in current:
            b = d['bbox']
            detections.append([*b, b[2]-b[0], b[3]-b[1], d['score']])
            matches.append(max((iou(b, g['bbox']) for g in truth), default=0.))
        if previous and int(r['tick']) == previous[0]+1:
            consecutive.extend(max((iou(d['bbox'], p['bbox']) for p in previous[1]), default=0.) for d in current)
        previous = int(r['tick']), current
    return dict(frames=len(rows), boxes=len(detections),
        received_empty_frames=empty, missing_or_invalid_detection_frames=missing,
        bbox_pixel_score={k:distribution([d[i] for d in detections]) for i,k in enumerate(('xmin','ymin','xmax','ymax','width','height','score'))},
        adjacent_frame_best_iou=distribution(consecutive),
        evaluation_only_GT_iou=distribution(matches),
        boxes_matching_visible_GT_iou_ge_half=sum(v >= .5 for v in matches),
        qualification='BBox continuity is not track identity. GT cannot authorize online exclusion. No projection points, depth distribution, raw velocity or per-object uncertainty bounds in CSV.')


def stationary_suffix(rows):
    start = len(rows)
    while start and abs(float(rows[start-1]['speed'])) <= .1:
        start -= 1
    return rows[start:]


def summarize_rows(rows):
    tail = stationary_suffix(rows)
    def window(selected):
        return dict(ticks=len(selected), tick_range=[int(selected[0]['tick']), int(selected[-1]['tick'])] if selected else None,
            route_s_range=[min(float(r['route_s']) for r in selected), max(float(r['route_s']) for r in selected)] if selected else None,
            fusion_reasons=dict(Counter(r['fusion_status'] for r in selected)),
            risk_reasons=dict(Counter(r['risk_reason'] for r in selected).most_common(8)),
            mode_reasons=dict(Counter(r['mode_reason'] for r in selected)),
            boxes=boxes(selected))
    requests = Counter(int(r['risk_request_count']) for r in rows)
    examples = {}
    for r in rows:
        if r['fusion_status'] in examples:
            continue
        examples[r['fusion_status']] = dict(tick=int(r['tick']), stamp_ns=int(r['stamp_ns']),
            predictions=json.loads(r['predictions_json']),
            diagnostics={k:v for k,v in json.loads(r['diagnostic_values_json']).items()
                         if k in ('/perception/fusion_status','/planning/risk_status')})
    return dict(full=window(rows), final_stationary_suffix=window(tail),
        risk_request_multiplicity=dict(requests), missing_risk_responses=requests[0],
        missing_targets=sum(int(r['target_count']) == 0 for r in rows),
        missing_commands=sum(r['command_received'].lower() not in ('true','1') for r in rows),
        examples=examples)


def analyze_case(folder, verify_source=True):
    manifest = json.loads((folder/'capture.json').read_text())
    summary = json.loads((folder/'evaluation/summary.json').read_text())
    events = json.loads((folder/'evaluation/events.json').read_text())
    with (folder/'evaluation/ticks.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    identities = [(int(r['tick']),int(r['stamp_ns'])) for r in rows]
    if not rows or any(b[0] != a[0]+1 or b[1] <= a[1] for a,b in zip(identities,identities[1:])):
        raise ValueError('NON_CONTIGUOUS_CSV')
    if (len(rows),identities[0][0],identities[-1][0]) != (summary['samples'],summary['start_tick'],summary['end_tick']):
        raise ValueError('SUMMARY_CSV_COVERAGE_MISMATCH')
    hashes = {str(p.relative_to(folder)):sha(p) for p in sorted(folder.rglob('*')) if p.is_file()}
    if hashes['scenario.yaml'] != manifest['scenario_sha256'] or hashes['bridge_evaluation.jsonl'] != manifest['bridge_receipt_sha256']:
        raise ValueError('CAPTURE_HASH_MISMATCH')
    # Source must match the actual trial commit, not today's working tree.
    mismatches = []
    if verify_source:
        for name, expected in manifest['source_sha256'].items():
            result = subprocess.run(['git','show',manifest['head']+':'+name],cwd=ROOT,capture_output=True)
            if result.returncode or hashlib.sha256(result.stdout).hexdigest() != expected:
                mismatches.append(name)
        if mismatches:
            raise ValueError('PINNED_SOURCE_MISMATCH:'+str(mismatches))
    for name, expected in summary['outputs_sha256'].items():
        if name not in ('ticks.csv','events.json') or sha(folder/'evaluation'/name) != expected:
            raise ValueError('EVALUATION_HASH_MISMATCH')
    if (summary['source_head'] != manifest['head'] or summary['run_id'] != manifest['run_id']
            or summary['bag_sha256'] != manifest['bag_sha256']):
        raise ValueError('SUMMARY_CAPTURE_MISMATCH')
    timing = analyze(folder)
    values = sorted(float(r['perception_judgment_ns'])/1e6 for r in rows if r['perception_judgment_ns'] not in ('','None'))
    timing['p95_nearest_rank_ms'] = values[math.ceil(.95*len(values))-1] if values else None
    timing['p95_definition'] = 'p95_nearest_rank_ms matches evaluation summary; other stats use linear interpolation.'
    if timing['p95_nearest_rank_ms'] != summary['perception_judgment_p95_ms']:
        raise ValueError('SUMMARY_P95_MISMATCH')
    timing.pop('longest_bridge_samples', None)
    timing['CSV_perception_judgment_ms'] = stats([float(r['perception_judgment_ns'])/1e6 for r in rows if r['perception_judgment_ns'] not in ('','None')])
    bridge_keys = []
    metadata = None
    for line in (folder/'bridge_evaluation.jsonl').open():
        r = json.loads(line)
        if r['kind'] == 'metadata':
            metadata = r
            if r['scenario_sha256'] != manifest['scenario_sha256']:
                raise ValueError('BRIDGE_SCENARIO_MISMATCH')
        if r['kind'] == 'frame':
            bridge_keys.append((r['tick'],r['stamp_ns']))
    if bridge_keys != identities:
        raise ValueError('BRIDGE_CSV_TICK_STAMP_MISMATCH')
    evidence = summarize_rows(rows)
    tail = evidence['final_stationary_suffix']['tick_range']
    required = dict(tick_range=[max(identities[0][0],tail[0]-80),tail[1]] if tail else [identities[0][0],identities[-1][0]],
        bag_sha256=manifest['bag_sha256'],
        topics=['/clock','/tf','/tf_static','/map/route','/map/zones','/ego/state',
            '/ego/camera/front/image_raw','/ego/camera/front/camera_info','/ego/lidar/points',
            '/perception/detections','/perception/objects','/perception/fusion_status',
            '/planning/zone_info','/planning/risk','/planning/risk_status','/planning/speed_requests',
            '/planning/rule_status','/system/health','/system/mode','/system/supervisor_response_grace',
            '/control/target_speed','/control/cmd','/sim/events','/sim/fault'],
        constants='Include initial static TF/route/zones even if before the requested interval. Keep original headers. GT is evaluation-only and separate.')
    return dict(head=manifest['head'], model_sha256=manifest['model_sha256'], scenario_sha256=manifest['scenario_sha256'],
        source_files_verified=len(manifest['source_sha256']) if verify_source else None,
        inputs_sha256=hashes, capture_settings=manifest['capture_settings'], launch_command=manifest['launch_command'],
        live_risk_parameters=(folder/'risk_evaluator.yaml').read_text(),
        metadata_conditions={k:metadata.get(k) for k in ('map','server_version','fixed_delta_seconds','synchronous_mode','weather','physics')},
        scenario=metadata['scenario'], events=events, timing=timing, evidence=evidence, raw_request=required,
        observed=dict(route_finished=summary['route_finished'], collision_observed=summary['collision_observed'],
            school_speed_over_30_ticks=summary['school_speed_over_30_ticks'], traversal_time_s=summary['traversal_time_s']),
        conclusion='incomplete' if not summary['route_finished'] else 'completed_in_recorded_trial')


def compare(old, new):
    return dict(same_scenario=old['scenario_sha256']==new['scenario_sha256'],
        same_model=old['model_sha256']==new['model_sha256'],
        capture_settings_changed={k:[old['capture_settings'].get(k),new['capture_settings'].get(k)]
            for k in set(old['capture_settings'])|set(new['capture_settings']) if old['capture_settings'].get(k)!=new['capture_settings'].get(k)},
        old_head=old['head'],new_head=new['head'],
        old_full_boxes=old['evidence']['full']['boxes'],new_full_boxes=new['evidence']['full']['boxes'],
        old_tail=old['evidence']['final_stationary_suffix'],new_tail=new['evidence']['final_stationary_suffix'],
        old_timing=old['timing'],new_timing=new['timing'],
        interpretation='Same scenario/model/settings do not imply same images/ego trajectory. Changed recovery changes the closed loop. Need paired raw frames/pose/TF to attribute optical/depth differences.')


def run(root, old):
    cases = {p.parent.name:analyze_case(p.parent) for p in sorted(root.glob('*/capture.json'))}
    comparisons = {}
    if old:
        for name,new in cases.items():
            prior = old/name
            if (prior/'capture.json').exists():
                comparisons[name] = compare(analyze_case(prior),new)
                a=json.loads((prior/'capture.json').read_text())['source_sha256']
                b=json.loads((root/name/'capture.json').read_text())['source_sha256']
                comparisons[name]['source_files_changed'] = [k for k in sorted(set(a)|set(b)) if a.get(k)!=b.get(k)]
    return dict(schema='troy.rules13.forensics.v1',cases=cases,rules10_comparison=comparisons,
        new_CARLA_runs=0,new_raw_sensor_replays=0,
        qualification='Reads recorded lab trials only. GT overlap is offline evidence, not an online safety certificate. Node cost/50ms attainment unmeasured. Persistent stops remain unresolved.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root',type=Path,required=True)
    parser.add_argument('--rules10',type=Path)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    result=run(args.root,args.rules10)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(result,stream,ensure_ascii=False,indent=2,allow_nan=False)
        stream.write('\n')
