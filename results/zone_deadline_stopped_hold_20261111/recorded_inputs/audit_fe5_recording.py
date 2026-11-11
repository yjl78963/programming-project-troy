from pathlib import Path
from collections import defaultdict,Counter
import csv,json
from datetime import datetime,timezone,timedelta
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

root=Path('/workspace/analysis_report/extracted/share_20261111_fe5.tar')
out=Path('/workspace/restore-review-20261111/fe5_recorded_audit');out.mkdir(exist_ok=True)
summary={}
for name in ['closed_s3_prop_fe5_det','closed_s2_d14_aeb_fe5_det']:
    rows=defaultdict(dict);first={};clocks=[]
    with next((root/name).glob('*.mcap')).open('rb') as f:
        reader=make_reader(f);s=reader.get_summary();stats=s.statistics
        meta=dict(messages=stats.message_count,start_log_ns=stats.message_start_time,end_log_ns=stats.message_end_time,
            start_kst=datetime.fromtimestamp(stats.message_start_time/1e9,timezone(timedelta(hours=9))).isoformat(),
            duration_s=(stats.message_end_time-stats.message_start_time)/1e9,
            topics=[dict(topic=c.topic,type=s.schemas[c.schema_id].name,count=stats.channel_message_counts[c.id]) for c in s.channels.values()])
        topics={'/ego/state','/planning/risk_status','/planning/aeb_status','/planning/occluder_status',
            '/perception/fusion_status','/planning/zone_info','/perception/objects','/tf_static','/ego/camera/front/camera_info','/clock'}
        for schema,c,m in reader.iter_messages(topics=topics):
            msg=deserialize_message(m.data,get_message(schema.name))
            if c.topic=='/clock':clocks.append(msg.clock.sec*10**9+msg.clock.nanosec);continue
            if c.topic in ('/tf_static','/ego/camera/front/camera_info'):
                if c.topic not in first:first[c.topic]=message_to_ordereddict(msg)
                continue
            if hasattr(msg,'tick'):
                tick=int(msg.tick);r=rows[tick]
                if c.topic=='/ego/state':r.update(tick=tick,stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,ego_s=msg.route_s,ego_speed=msg.speed,ego_log_ns=m.log_time)
                if c.topic=='/planning/zone_info':r['zone_count']=r.get('zone_count',0)+1;r['zone_log_ns']=m.log_time
                if c.topic=='/perception/objects':r['objects_count']=len(msg.objects)
            else:
                for item in msg.status:
                    v={x.key:x.value for x in item.values}
                    if 'tick' not in v:continue
                    tick=int(v['tick']);r=rows[tick];key=c.topic.split('/')[-1]
                    r[key]=item.message;r[key+'_values']=json.dumps(v,separators=(',',':'))
        data=[r for k,r in sorted(rows.items()) if 'ego_s' in r]
        for r in data:
            r['zone_log_delay_ms']=(r['zone_log_ns']-r['ego_log_ns'])/1e6 if 'zone_log_ns' in r else None
        fields=sorted({k for r in data for k in r})
        with (out/(name+'.csv')).open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=fields,lineterminator='\n');w.writeheader();w.writerows(data)
        risk=Counter(r.get('risk_status') for r in data)
        missing=[r for r in data if r.get('risk_status','').startswith('NO_REQUEST:')]
        meta.update(ego_ticks=len(data),tick_range=[data[0]['tick'],data[-1]['tick']],ego_s_range=[min(r['ego_s'] for r in data),max(r['ego_s'] for r in data)],
            recorded_risk_reasons=dict(risk),recorded_risk_missing=len(missing),recorded_missing_risk_s_range=[min(r['ego_s'] for r in missing),max(r['ego_s'] for r in missing)] if missing else None,
            recorded_zone_count=sum(r.get('zone_count',0) for r in data),clock_count=len(clocks),clock_range=[min(clocks),max(clocks)],first_static_and_camera=first)
        summary[name]=meta
(out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2,default=lambda x:x.tolist())+'\n')
print(json.dumps({n:{k:v for k,v in x.items() if k in ['ego_ticks','tick_range','recorded_risk_missing','recorded_risk_reasons','recorded_missing_risk_s_range','ego_s_range']} for n,x in summary.items()},ensure_ascii=False))
