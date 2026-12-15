#!/usr/bin/env python3
"""Reproducible rules10/11 receipt analysis and controller-only window replay."""
import argparse
import csv
import hashlib
import json
from collections import Counter
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/pp_planning'))
from pp_planning.observation_recovery import ObservationRecovery
from analyze_pipeline_timing import analyze, stats


def analyze_case(folder):
    rows = list(csv.DictReader((folder/'evaluation/ticks.csv').open()))
    gate = ObservationRecovery()
    releases, before = [], False
    first_hold = first_stopped_hold = None
    normalization = Counter()
    for row in rows:
        tick = int(row['tick'])
        hold = row['risk_reason'].startswith('FUSION_OBSERVATION_HOLD:')
        if hold and first_hold is None:
            first_hold = tick
        # Use the recorded runtime normalization; do not invent negative-speed handling.
        diagnostics = json.loads(row['diagnostic_values_json'] or '{}')
        values = next((s['values'] for s in diagnostics.get('/system/supervisor_response_grace', [])
                       if s['values'].get('tick') == tick), {})
        evidence = values.get('ego_speed_normalization', {})
        speed = float(evidence.get('used_speed', row['speed']))
        if evidence:
            normalization['recorded'] += 1
        else:
            normalization['unavailable_raw_used'] += 1
        if hold and 0 <= speed <= .1 and first_stopped_hold is None:
            first_stopped_hold = tick
        active = gate.update(tick, int(row['stamp_ns']), speed, hold=hold,
            complete=int(row['risk_request_count']) > 0 and not hold,
            emergency=row['risk_emergency'].lower() in ('true','1'))
        if before and not active:
            releases.append(tick)
        before = active
    hashes = {str(p.relative_to(folder)): hashlib.sha256(p.read_bytes()).hexdigest()
              for p in (folder/'capture.json', folder/'bridge_evaluation.jsonl', folder/'evaluation/ticks.csv')}
    timing = analyze(folder)
    pj_by_risk = {}
    for label, selected in (
        ('risk_response_present', [r for r in rows if int(r['risk_request_count']) > 0]),
        ('risk_response_absent', [r for r in rows if int(r['risk_request_count']) == 0])):
        pj_by_risk[label] = stats([float(r['perception_judgment_ns'])/1e6 for r in selected
                                  if r['perception_judgment_ns'] not in ('','None')])
    return dict(source_sha256=hashes, ticks=len(rows), timing=timing,
        perception_judgment_by_risk_response_ms=pj_by_risk,
        fusion_reasons=dict(Counter(r['fusion_status'] for r in rows)),
        stopped_fusion_reasons=dict(Counter(r['fusion_status'] for r in rows if abs(float(r['speed']))<=.1)),
        controller_only_replay=dict(first_hold_tick=first_hold, first_stopped_hold_tick=first_stopped_hold,
            release_ticks=releases, speed_evidence=dict(normalization),
            first_release_delay_s=(releases[0]-first_stopped_hold)*.05 if releases and first_stopped_hold else None,
            interpretation='Recorded old inputs, existing speed normalization, gate only. Does not recompute sensors/Risk or simulate new vehicle motion. No driving success claim.'))


def run(root):
    return dict(cases={str(p.parent.relative_to(root)): analyze_case(p.parent)
                      for p in sorted(root.glob('rules*/*/capture.json'))},
                CARLA_runs=0, raw_sensor_replays=0,
                qualification='Existing lab receipts only. Serial bridge publish/after-publish intervals are observed; node attribution requires enabled spans. Percentiles must not be added.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    result = run(args.root)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, ensure_ascii=False)
        stream.write('\n')
