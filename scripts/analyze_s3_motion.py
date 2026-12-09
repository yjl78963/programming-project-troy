#!/usr/bin/env python3
"""Audit S3 recorded motion. No control replay, policy tuning or scenario PASS."""
import argparse
import csv
import io
import json
import math
from pathlib import Path
import tarfile

from final_validation_core import sha

DEFAULT_GATES={'approach':[38.,52.6],'creep':[52.9,61.],'school':[10.,90.]}


def number(value, optional=False):
    if optional and (value is None or value==''):
        return None
    try:
        result=float(value)
    except (ValueError,TypeError):
        raise ValueError('INVALID_NUMERIC_SAMPLE') from None
    if not math.isfinite(result):
        raise ValueError('NONFINITE_NUMERIC_SAMPLE')
    return result


def boolean(value):
    if value in (None,''):
        return None
    if value in (True,1,'1','True','true'):
        return True
    if value in (False,0,'0','False','false'):
        return False
    raise ValueError('INVALID_BOOLEAN_SAMPLE')


def normalize(raw, legacy_dt=None):
    if not raw:
        raise ValueError('EMPTY_MOTION_CSV')
    modern='stamp_ns' in raw[0] and 'speed' in raw[0]
    required={'tick','route_s'}|({'stamp_ns','speed','accel'} if modern else {'ego_speed'})
    if not required<=raw[0].keys():
        raise ValueError('MISSING_MOTION_COLUMNS')
    if legacy_dt is not None and (not math.isfinite(legacy_dt) or not 0<legacy_dt<=.25):
        raise ValueError('INVALID_DECLARED_TICK_PERIOD')
    rows=[]
    for item in raw:
        tick=int(item['tick'])
        t=int(item['stamp_ns']) if modern else (
            round((tick-int(raw[0]['tick']))*legacy_dt*1e9) if legacy_dt is not None else None)
        row=dict(tick=tick,time_ns=t,route_s=number(item['route_s']),
            speed=number(item['speed' if modern else 'ego_speed']),
            accel=number(item.get('accel'),optional=True) if modern else None,
            target_speed=number(item.get('target_speed' if modern else 'target_v'),optional=True),
            target_emergency=boolean(item.get('emergency' if modern else 'target_em')),
            risk_emergency=boolean(item.get('risk_emergency' if modern else 'risk_em')),
            risk_reason=str(item.get('risk_reason') or ''),
            mode_reason=item.get('mode_reason',''))
        if tick<0 or modern and t<=0:
            raise ValueError('INVALID_TICK_OR_STAMP')
        if modern and item.get('risk_request_count') not in (None,'','1'):
            row['risk_emergency']=None;row['risk_reason']=''
        if rows:
            previous=rows[-1]
            if tick!=previous['tick']+1:
                raise ValueError('NONCONTIGUOUS_OR_DUPLICATE_TICKS')
            if t is not None and not 0<t-previous['time_ns']<=250_000_000:
                raise ValueError('NONMONOTONIC_OR_GAPPED_TIME')
        rows.append(row)
    return rows,('recorded_header_stamp' if modern else
                 'declared_tick_period' if legacy_dt is not None else 'time_unavailable')


def crossing(rows,gate):
    """First forward crossing, with linear interpolation; never extrapolate."""
    for previous,current in zip(rows,rows[1:]):
        if previous['route_s']<=gate<=current['route_s'] and current['route_s']>previous['route_s']:
            fraction=(gate-previous['route_s'])/(current['route_s']-previous['route_s'])
            time_ns=(previous['time_ns']+fraction*(current['time_ns']-previous['time_ns'])
                     if previous['time_ns'] is not None and current['time_ns'] is not None else None)
            return dict(before_tick=previous['tick'],after_tick=current['tick'],
                        fraction=fraction,time_ns=time_ns)
    return None


def audit(rows, clock_source, gates=None, stop_speed=.1, creep_cap=1.):
    gates=DEFAULT_GATES if gates is None else gates
    if (not math.isfinite(stop_speed) or stop_speed<0 or not math.isfinite(creep_cap)
        or creep_cap<0 or not gates or any(len(v)!=2 or not all(math.isfinite(x) for x in v)
                                    or v[0]>=v[1] for v in gates.values())):
        raise ValueError('INVALID_MOTION_POLICY')
    stages={}
    for name,(start,end) in gates.items():
        selected=[r for r in rows if start<=r['route_s']<=end]
        first,last=crossing(rows,start),crossing(rows,end)
        complete=bool(first and last and first['after_tick']<=last['after_tick'])
        duration=((last['time_ns']-first['time_ns'])/1e9 if complete
                  and first['time_ns'] is not None and last['time_ns'] is not None else None)
        measured=[max(0.,-r['accel']) for r in selected if r['accel'] is not None]
        measured_max=max(measured) if measured and len(measured)==len(selected) else None
        risk_complete=bool(selected) and all(r['risk_emergency'] is not None and (not r['risk_emergency'] or bool(r['risk_reason'])) for r in selected)
        envelope=[r['tick'] for r in selected if r['risk_emergency'] is True
                  and 'STOPPING_ENVELOPE_EXCEEDED' in r['risk_reason']]
        stops=[];abrupt=[];differences=[]
        for previous,current in zip(rows,rows[1:]):
            if not start<=current['route_s']<=end:
                continue
            if abs(previous['speed'])>stop_speed and abs(current['speed'])<=stop_speed:
                stops.append(current['tick'])
                if previous['speed']>=.5:
                    abrupt.append(dict(tick=current['tick'],previous_speed=previous['speed'],
                                       speed=current['speed']))
            if previous['time_ns'] is not None:
                differences.append(dict(tick=current['tick'],deceleration=max(0.,
                    (previous['speed']-current['speed'])/((current['time_ns']-previous['time_ns'])/1e9))))
        stages[name]=dict(gates_m=[start,end],sample_count=len(selected),
            gate_interval_complete=complete,start_crossing=first,end_crossing=last,
            interpolated_duration_s=duration,
            sample_speed_mean_mps=sum(r['speed'] for r in selected)/len(selected) if selected else None,
            sample_speed_min_mps=min((r['speed'] for r in selected),default=None),
            sample_speed_max_mps=max((r['speed'] for r in selected),default=None),
            stop_entry_ticks=stops,abrupt_one_tick_stop_events=abrupt,
            low_speed_ticks=[r['tick'] for r in selected if abs(r['speed'])<=stop_speed],
            target_missing_ticks=[r['tick'] for r in selected if r['target_speed'] is None],
            risk_emergency_missing_ticks=[r['tick'] for r in selected if r['risk_emergency'] is None],
            envelope_emergency_ticks=envelope,
            envelope_emergency_count=len(envelope) if risk_complete else None,
            max_measured_deceleration_mps2=measured_max,
            max_speed_difference_deceleration_mps2=max((r['deceleration'] for r in differences),default=None),
            max_speed_difference_tick=max(differences,key=lambda r:r['deceleration'])['tick'] if differences else None)
    approach,creep=stages.get('approach'),stages.get('creep')
    return dict(schema='troy.s3.motion.v1',clock_source=clock_source,gates_m=gates,
        declared_tick_period_s=(rows[1]['time_ns']-rows[0]['time_ns'])/1e9
            if clock_source=='declared_tick_period' and len(rows)>1 else None,
        stop_speed_mps=stop_speed,creep_cap_mps=creep_cap,rows=len(rows),
        first_tick=rows[0]['tick'],last_tick=rows[-1]['tick'],stages=stages,
        checks=dict(
            approach_envelope_emergency_zero=(approach['envelope_emergency_count']==0
                if approach and approach['gate_interval_complete'] and approach['envelope_emergency_count'] is not None else None),
            approach_measured_deceleration_le_3=(approach['max_measured_deceleration_mps2']<=3.
                if approach and approach['gate_interval_complete'] and approach['max_measured_deceleration_mps2'] is not None else None),
            creep_stop_entries_zero=(not creep['stop_entry_ticks']
                if creep and creep['gate_interval_complete'] else None),
            creep_measured_speed_le_cap=(creep['sample_speed_max_mps']<=creep_cap
                if creep and creep['gate_interval_complete'] and creep['sample_speed_max_mps'] is not None else None)),
        route_finished=None,collision_log_complete=None,collision_observed=None,
        front_clearance_m=None,whole_pipeline_processing_ms=None,
        traversal_increase_vs_unoccluded_pct=None,scenario_passed=None,
        qualifications=[
            'Linear gate interpolation is an estimate; no time is extrapolated from an unfinished segment.',
            'Legacy CSV time requires an explicit declared tick period; its speed-difference deceleration is not recorded EgoState.accel.',
            'Sample mean speed is not a time-weighted mean and gate duration differs from number_of_rows times dt.',
            'Missing risk emergencies remain unknown. Observer latency_ms is never used as pipeline processing time.',
            'Motion CSV alone cannot prove collision-free driving, route_finished, bbox clearance or the unoccluded +20% target.'])


def compare(before,after):
    if (before.get('schema')!='troy.s3.motion.v1' or after.get('schema')!='troy.s3.motion.v1'
        or before['gates_m']!=after['gates_m'] or before['stop_speed_mps']!=after['stop_speed_mps']
        or before['creep_cap_mps']!=after['creep_cap_mps'] or before['clock_source']!=after['clock_source']
        or before.get('declared_tick_period_s')!=after.get('declared_tick_period_s')):
        raise ValueError('INCOMPATIBLE_MOTION_REPORTS')
    differences={}
    for name in before['stages']:
        a,b=before['stages'][name],after['stages'][name]
        differences[name]={key:(b[key]-a[key] if a[key] is not None and b[key] is not None else None)
            for key in ('interpolated_duration_s','envelope_emergency_count',
                        'sample_speed_mean_mps','max_measured_deceleration_mps2')}
        differences[name]['stop_entry_count_delta']=len(b['stop_entry_ticks'])-len(a['stop_entry_ticks'])
    return dict(before=before.get('label'),after=after.get('label'),deltas=differences,
                same_conditions_verified=False,causal_improvement_verified=False,
                scope='Descriptive differences between recorded runs; not a controlled counterfactual or scenario PASS.')


def read_input(args):
    source={}
    if args.archive:
        if not args.member:
            raise ValueError('ARCHIVE_MEMBER_REQUIRED')
        before=sha(args.archive)
        with tarfile.open(args.archive) as archive:
            member=archive.getmember(args.member)
            if not member.isfile() or not 0<member.size<=20_000_000:
                raise ValueError('INVALID_OR_OVERSIZED_CSV_MEMBER')
            raw=archive.extractfile(member).read()
        if sha(args.archive)!=before:
            raise ValueError('ARCHIVE_CHANGED_DURING_READ')
        source=dict(path=str(args.archive.resolve()),archive_sha256=before,member=args.member)
    else:
        path=((args.evaluation or args.capture/'evaluation')/'ticks.csv') if args.capture else args.csv
        if path.stat().st_size>20_000_000:
            raise ValueError('CSV_TOO_LARGE')
        raw=path.read_bytes();source=dict(path=str(path.resolve()))
    import hashlib
    source['csv_sha256']=hashlib.sha256(raw).hexdigest()
    parsed=list(csv.DictReader(io.StringIO(raw.decode('utf-8-sig'))))
    return parsed,source


def main():
    p=argparse.ArgumentParser(description=__doc__)
    group=p.add_mutually_exclusive_group(required=True)
    group.add_argument('--csv',type=Path)
    group.add_argument('--archive',type=Path)
    group.add_argument('--capture',type=Path)
    p.add_argument('--member')
    p.add_argument('--evaluation',type=Path,help='Capture evaluation directory; defaults to capture/evaluation')
    p.add_argument('--legacy-dt',type=float)
    p.add_argument('--label',default='recorded_s3')
    p.add_argument('--creep-cap',type=float,default=1.)
    p.add_argument('--compare-before',type=Path)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    try:
        if a.output.exists():
            raise ValueError('OUTPUT_EXISTS')
        if a.capture and a.output.resolve().is_relative_to((a.capture/'bag').resolve()):
            raise ValueError('OUTPUT_INSIDE_SOURCE_BAG')
        if a.evaluation and not a.capture:
            raise ValueError('EVALUATION_DIRECTORY_REQUIRES_CAPTURE')
        raw,source=read_input(a)
        rows,clock=normalize(raw,a.legacy_dt)
        report=audit(rows,clock,creep_cap=a.creep_cap)
        report.update(label=a.label,source=source,analyzer_sha256=sha(Path(__file__)))
        if a.capture:
            manifest=json.loads((a.capture/'capture.json').read_text())
            evaluation=a.evaluation or a.capture/'evaluation'
            summary=json.loads((evaluation/'summary.json').read_text())
            if summary.get('outputs_sha256',{}).get('ticks.csv')!=source['csv_sha256']:
                raise ValueError('EVALUATION_CSV_HASH_MISSING_OR_MISMATCHED')
            if manifest['run_id']!=summary['run_id']:
                raise ValueError('CAPTURE_SUMMARY_RUN_MISMATCH')
            report['capture_context']=dict(run_id=manifest['run_id'],case=manifest['case'],
                head=manifest['head'],parameters_verified=manifest['parameters_verified'])
            for key in ('route_finished','collision_log_complete','collision_observed'):
                report[key]=summary[key]
        comparison=compare(json.loads(a.compare_before.read_text()),report) if a.compare_before else None
        a.output.mkdir(parents=True)
        (a.output/'motion.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        if comparison:
            (a.output/'comparison.json').write_text(json.dumps(comparison,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
        print(json.dumps(dict(label=a.label,checks=report['checks'],output=str(a.output)),ensure_ascii=False))
        return 0
    except Exception as error:
        print(type(error).__name__+': '+str(error))
        return 2


if __name__=='__main__':
    raise SystemExit(main())
