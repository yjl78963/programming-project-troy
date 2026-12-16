#!/usr/bin/env python3
"""Read original integration CSV bytes from a Drive archive; report decision evidence."""
import argparse
from collections import Counter
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import tarfile


KEYS=('tick','route_s','ego_speed','health_ok','n_occ','zone_type','zone_v','zone_reason',
      'risk_v','risk_reason','risk_em','target_v','target_em','target_src','mode_reason','latency_ms')


def window(rows, index, radius=3):
    return [{k:r[k] for k in KEYS} for r in rows[max(0,index-radius):index+radius+1]]


def ranges(rows):
    result=[]
    for row in rows:
        tick=int(row['tick'])
        if not result or tick!=result[-1]['last_tick']+1:
            result.append(dict(first_tick=tick,last_tick=tick,count=1))
        else:
            result[-1]['last_tick']=tick;result[-1]['count']+=1
    return result


def audit(archive, member):
    before=hashlib.sha256(archive.read_bytes()).hexdigest()
    with tarfile.open(archive) as bundle:
        entry=bundle.getmember(member)
        if not entry.isfile() or not 0<entry.size<=20_000_000:raise ValueError('CSV_MEMBER_NOT_BOUNDED_FILE')
        raw=bundle.extractfile(entry).read()
    rows=list(csv.DictReader(io.StringIO(raw.decode('utf-8-sig'))))
    if not rows or not set(KEYS)<=set(rows[0]):raise ValueError('MISSING_REQUIRED_CSV_COLUMNS')
    ticks=[int(r['tick']) for r in rows]
    if ticks!=list(range(ticks[0],ticks[0]+len(ticks))):raise ValueError('NONCONTIGUOUS_OR_DUPLICATE_TICKS')
    for row in rows:
        if any(not math.isfinite(float(row[k])) for k in ('route_s','ego_speed')):raise ValueError('INVALID_EGO_VALUES')
    corridor=[i for i,r in enumerate(rows) if r['zone_reason']=='LIDAR_CORRIDOR_BLOCKED']
    unknown=[i for i,r in enumerate(rows) if r['zone_reason']=='LIDAR_UNKNOWN_STOP']
    first=corridor[0] if corridor else None
    stopped=next((i for i,r in enumerate(rows) if first is not None and i>=first and abs(float(r['ego_speed']))<=.1),None)
    school=[r for r in rows if r['zone_type']=='1']
    latencies=[float(r['latency_ms']) for r in rows if r['latency_ms']!='']
    missing=[r['tick'] for r in rows if r['target_v']=='']
    if hashlib.sha256(archive.read_bytes()).hexdigest()!=before:raise ValueError('ARCHIVE_CHANGED')
    return dict(status='analyzed',archive=str(archive),archive_sha256=before,member=member,
        member_sha256=hashlib.sha256(raw).hexdigest(),rows=len(rows),tick_range=[ticks[0],ticks[-1]],
        route_s_range=[float(rows[0]['route_s']),float(rows[-1]['route_s'])],
        zone_reasons=dict(Counter(r['zone_reason'] for r in rows)),
        risk_reasons=dict(Counter(r['risk_reason'] for r in rows)),
        unknown_stop_ranges=ranges([rows[i] for i in unknown]),
        unknown_stop_contexts=[window(rows,i) for i in unknown if not rows[i]['mode_reason'].startswith('STARTUP')],
        corridor_blocked_ranges=ranges([rows[i] for i in corridor]),
        first_corridor_context=window(rows,first) if first is not None else [],
        first_low_speed_after_corridor=window(rows,stopped) if stopped is not None else [],
        corridor_zero_target_rows=sum(rows[i]['target_v']=='0.0' for i in corridor),
        corridor_zero_target_from_zone_rows=sum(rows[i]['target_v']=='0.0' and rows[i]['target_src']=='zone' for i in corridor),
        missing_target_ticks=missing,health_non_ok_ticks=[r['tick'] for r in rows if r['health_ok']!='1'],
        latched_reason_ticks=[r['tick'] for r in rows if 'LATCH' in r['mode_reason']],
        school_zone_ticks=len(school),school_max_kmh=max((abs(float(r['ego_speed']))*3.6 for r in school),default=None),
        school_over_30_ticks=[r['tick'] for r in school if abs(float(r['ego_speed']))*3.6>30.],
        observer_latency=dict(samples=len(latencies),negative_samples=sum(v<0 for v in latencies),
            scope='integ_watch target callback monotonic time minus ego callback monotonic time; not node processing'),
        front_clearance_m=None,processing_ns=None,route_finished_confirmed=None,
        limitations=['CSV lacks per-sample timestamps, cloud/TF/route geometry, candidate identities and dimensions',
                     'CSV observation cannot identify physical blockage versus projection/cluster error',
                     'Missing final target row is preserved, not filled from the preceding tick'])


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--archive',type=Path,required=True)
    p.add_argument('--member',default='closed_s1_prop_cb1.csv');p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();r=audit(a.archive,a.member);a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(r,ensure_ascii=False,indent=2)+'\n')
    print('STOP_CSV_AUDIT',r['status'],r['rows'],r['zone_reasons'])
