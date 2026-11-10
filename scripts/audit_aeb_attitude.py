#!/usr/bin/env python3
"""Pair recorded Ego/AEB rejection ticks without running nodes or altering limits."""
import argparse
from collections import Counter
import hashlib
from html import escape
import json
from pathlib import Path
import sqlite3
import tempfile

from pp_safety.aeb_attitude_audit import classify_attitude

TOPICS={'/ego/state','/planning/aeb_status','/planning/speed_requests','/control/target_speed','/system/mode'}


def messages(bag):
    if not bag.exists():raise FileNotFoundError('BAG_PATH_NOT_FOUND: '+str(bag))
    files=[bag] if bag.is_file() and bag.suffix=='.db3' else sorted(bag.glob('*.db3'))
    if files:
        for path in files:
            with sqlite3.connect(path.resolve().as_uri()+'?mode=ro',uri=True) as db:
                topics={row[0]:(row[1],row[2]) for row in db.execute('select id,name,type from topics') if row[1] in TOPICS}
                if not topics:continue
                placeholders=','.join('?' for _ in topics)
                for topic,data,timestamp in db.execute('select topic_id,data,timestamp from messages where topic_id in ('+placeholders+') order by timestamp',tuple(topics)):
                    name,kind=topics[topic];yield name,kind,bytes(data),int(timestamp)
        return
    if bag.is_file() and bag.suffix!='.mcap':raise ValueError('Expected closed rosbag folder, db3 or mcap')
    mcap_files=[bag] if bag.is_file() else sorted(bag.glob('*.mcap'))
    if not mcap_files:raise ValueError('NO_SUPPORTED_BAG_FILES')
    try:
        from mcap.reader import make_reader
    except ImportError:
        make_reader=None
    if make_reader is not None:
        for path in mcap_files:
            with path.open('rb') as stream:
                for schema,channel,msg in make_reader(stream).iter_messages(topics=TOPICS):
                    if schema is None or channel.message_encoding!='cdr':raise ValueError('MCAP_REQUIRES_TYPED_CDR')
                    yield channel.topic,schema.name,bytes(msg.data),int(msg.log_time)
        return
    import rosbag2_py
    reader=rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='mcap'),rosbag2_py.ConverterOptions('',''))
    types={t.name:t.type for t in reader.get_all_topics_and_types()}
    while reader.has_next():
        name,data,timestamp=reader.read_next()
        if name in TOPICS:yield name,types[name],bytes(data),int(timestamp)


def audit(bag,start,end,max_tilt,max_yaw_rate):
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    egos={};ego_bytes={};reasons={};status_stamps={};requests=set();targets={};modes={};digest=hashlib.sha256();counts=Counter();types={}
    for topic,kind,data,_ in messages(bag):
        if kind not in types:types[kind]=get_message(kind)
        msg=deserialize_message(data,types[kind]);counts[topic]+=1
        digest.update(topic.encode()+data)
        if topic=='/planning/aeb_status':
            for item in msg.status:
                fields={v.key:v.value for v in item.values}
                if 'tick' in fields:
                    tick=int(fields['tick']);reasons.setdefault(tick,[]).append(item.message)
                    if 'PLANAR_CONSTANT_HEADING_MODEL_EXCEEDED' in item.message:
                        stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
                        status_stamps.setdefault(tick,set()).add(stamp)
            continue
        tick=int(msg.tick)
        if topic=='/ego/state':
            stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
            if tick in egos and egos[tick][0]!=stamp:raise ValueError('MULTIPLE_SESSIONS_WITH_REUSED_TICKS')
            if tick in ego_bytes and ego_bytes[tick]!=data:raise ValueError('CONFLICTING_EGO_MESSAGES_FOR_TICK')
            ego_bytes[tick]=data
            q=msg.pose.orientation
            egos[tick]=(stamp,classify_attitude((q.x,q.y,q.z,q.w),msg.yaw_rate,max_tilt=max_tilt,max_yaw_rate=max_yaw_rate),float(msg.speed))
        elif topic=='/planning/speed_requests' and msg.source=='aeb_baseline':requests.add(tick)
        elif topic=='/control/target_speed':targets[tick]=dict(speed=msg.speed,emergency=msg.emergency)
        elif topic=='/system/mode':modes[tick]=msg.reason
    rejected={t:r for t,r in reasons.items() if (start is None or t>=start) and (end is None or t<=end)
              and any('PLANAR_CONSTANT_HEADING_MODEL_EXCEEDED' in x for x in r)}
    rows=[]
    for tick,why in sorted(rejected.items()):
        row=dict(tick=tick,reasons=why,aeb_request_present=tick in requests,target=targets.get(tick),mode_reason=modes.get(tick))
        if tick in egos:
            stamp,attitude,speed=egos[tick];row.update(stamp_ns=stamp,ego_speed=speed,**attitude)
            recorded_stamps=status_stamps.get(tick,set());row['aeb_status_stamp_ns']=sorted(recorded_stamps)
            if not recorded_stamps or 0 in recorded_stamps:row['classification']='AEB_STATUS_HEADER_NOT_VERIFIED'
            elif recorded_stamps!={stamp}:row['classification']='EGO_AEB_STAMP_MISMATCH'
        else:row['classification']='EGO_NOT_RECORDED'
        rows.append(row)
    classifications=Counter(r['classification'] for r in rows)
    in_range=lambda tick:(start is None or tick>=start) and (end is None or tick<=end)
    selected_egos=[t for t in egos if in_range(t)]
    reason_counts=Counter(reason for t,values in reasons.items() if in_range(t) for reason in values)
    complete=bool(selected_egos and any(in_range(t) for t in reasons))
    return dict(status='audited' if complete else 'inconclusive',source=str(bag),source_message_counts=dict(counts),
        selected_messages_sha256=digest.hexdigest(),limits=dict(max_tilt=max_tilt,max_yaw_rate=max_yaw_rate),
        rejected_ticks=len(rows),classifications=dict(classifications),rows=rows,
        ego_tick_range=[min(egos),max(egos)] if egos else None,
        inspected_tick_range=dict(start=start,end=end),all_AEB_status_reasons_in_range=dict(reason_counts),
        tilt_exceeded_on_paired_rejection_ticks=bool(classifications['TILT_ONLY']+classifications['TILT_AND_YAW']),
        note='Only recorded model-rejection ticks with matching Ego headers support a cause. Source provenance remains operator-supplied. No control node, limit or vehicle behavior is changed.')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--bag',type=Path,required=True)
    p.add_argument('--start-tick',type=int);p.add_argument('--end-tick',type=int)
    p.add_argument('--max-tilt',type=float,default=.02);p.add_argument('--max-yaw-rate',type=float,default=.05)
    p.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/aeb_attitude_audit')
    args=p.parse_args()
    if args.start_tick is not None and args.end_tick is not None and args.start_tick>args.end_tick:p.error('start-tick must not exceed end-tick')
    args.output_root=args.output_root.expanduser();args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='aeb_attitude_',dir=args.output_root))
    try:
        result=audit(args.bag.expanduser(),args.start_tick,args.end_tick,args.max_tilt,args.max_yaw_rate)
        code=0 if result['status']=='audited' else 2
    except Exception as error:result=dict(status='error',error=type(error).__name__+':'+str(error));code=2
    (out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    (out/'index.html').write_text('<meta charset="utf-8"><h1>AEB attitude audit</h1><pre>'+escape(json.dumps(result,ensure_ascii=False,indent=2))+'</pre>')
    print('REPORT_HTML='+str(out/'index.html')+'\nRESULT_DIR='+str(out)+'\n'+
          ('AEB_ATTITUDE_AUDIT_COMPLETE' if code==0 else 'AEB_ATTITUDE_AUDIT_INCONCLUSIVE'),flush=True)
    return code


if __name__=='__main__':raise SystemExit(main())
