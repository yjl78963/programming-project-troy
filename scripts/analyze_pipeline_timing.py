#!/usr/bin/env python3
"""Offline span statistics and matched bridge intervals, never sums overlapping nodes."""
import argparse
from collections import defaultdict
import json
from pathlib import Path
import statistics


def stats(values):
    values = sorted(values)
    if not values:return None
    def percentile(q):
        at = (len(values)-1)*q
        low = int(at)
        return values[low]+(values[min(low+1,len(values)-1)]-values[low])*(at-low)
    return dict(n=len(values), mean=statistics.mean(values), p50=percentile(.5),
                p95=percentile(.95), p99=percentile(.99), maximum=values[-1],
                over50_fraction=sum(v>50 for v in values)/len(values))


def analyze(capture):
    capture = Path(capture)
    manifest = json.loads((capture/'capture.json').read_text())
    spans = []
    for path in sorted((capture/'pipeline_timing').glob('spans-*.jsonl')):
        for line in path.read_text().splitlines():
            row = json.loads(line)
            if row['run_id'] != manifest['run_id']:raise ValueError('TIMING_RUN_ID_MISMATCH')
            if row['end_ns'] < row['start_ns']:raise ValueError('INVALID_TIMING_SPAN')
            spans.append(row)
    groups = defaultdict(list)
    by_tick = defaultdict(list)
    for row in spans:
        groups[row['stage']].append(row)
        by_tick[(row['tick'],row['stamp_ns'])].append(row)
    stages = {stage:dict(elapsed_ms=stats([r['elapsed_ms'] for r in rows]),
        thread_cpu_ms=stats([r['thread_cpu_ms'] for r in rows]),
        ego_received_to_callback_end_ms=stats([r['ego_received_to_callback_end_ms'] for r in rows
            if r.get('ego_received_to_callback_end_ms') is not None]),
        longest_samples=sorted(rows,key=lambda r:r['elapsed_ms'],reverse=True)[:10])
        for stage, rows in groups.items()}
    bridge = []
    bridge_stages = defaultdict(list)
    pj = []
    slow_parts = defaultdict(list)
    receipts = capture/'bridge_evaluation.jsonl'
    if receipts.exists():
        for line in receipts.read_text().splitlines():
            r = json.loads(line)
            if r['run_id'] != manifest['run_id']:raise ValueError('BRIDGE_RUN_ID_MISMATCH')
            if r['kind'] != 'frame':continue
            pj_ms = None
            start, end = r.get('perception_judgment_start_ns'), r.get('perception_judgment_end_ns')
            if start is not None and end is not None:
                if type(start) is not int or type(end) is not int or start > end:
                    raise ValueError('INVALID_PERCEPTION_JUDGMENT_INTERVAL')
                pj_ms = (end-start)/1e6
                pj.append(pj_ms)
            if r.get('stage_times'):
                t=r['stage_times']
                chain=[r['start_ns'],t['sensor_wait_start_ns'],t['sensor_wait_end_ns'],
                    t['publish_start_ns'],t['publish_end_ns'],r['perception_judgment_end_ns'],r['end_ns']]
                if (any(type(v) is not int for v in chain) or chain!=sorted(chain)
                        or t['publish_start_ns'] != r.get('perception_judgment_start_ns')):
                    raise ValueError('INVALID_BRIDGE_STAGE_TIMES')
                for name,start,end in [('sensor_wait',chain[1],chain[2]),
                    ('publish_conversion_visibility',chain[3],chain[4]),
                    ('after_publish_to_command',chain[4],chain[5]),('control_apply',chain[5],chain[6])]:
                    value = (end-start)/1e6
                    bridge_stages[name].append(value)
                    if pj_ms is not None and pj_ms>50 and name in ('publish_conversion_visibility','after_publish_to_command'):
                        slow_parts[name].append(value)
            concurrent = by_tick[(r['tick'],r['stamp_ns'])]
            bridge.append(dict(tick=r['tick'],elapsed_ms=(r['end_ns']-r['start_ns'])/1e6,
                stage_spans=concurrent))
    return dict(run_id=manifest['run_id'], source_head=manifest.get('head'),
        capture_settings=manifest.get('capture_settings'),stages=stages,
        bridge_stages_ms={k:stats(v) for k,v in bridge_stages.items()},
        perception_judgment_ms=stats(pj),
        node_span_instrumentation=manifest.get('pipeline_timing'),
        node_span_count=len(spans),
        slow_perception_judgment_serial_parts_ms={k:stats(v) for k,v in slow_parts.items()},
        bridge_cycle_ms=stats([r['elapsed_ms'] for r in bridge]),
        longest_bridge_samples=sorted(bridge,key=lambda r:r['elapsed_ms'],reverse=True)[:10],
        qualification='Elapsed callback/worker/core spans and thread CPU are separate. Ego receipt to callback end includes local waiting, preparation and execution; it is not transport-only latency. ROS bag receive timestamps do not prove DDS one-way latency. Nested/parallel spans are not additive. Missing stages remain unmeasured.')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args()
    result=analyze(args.capture)
    with args.output.open('x') as stream:json.dump(result,stream,ensure_ascii=False,indent=2)
