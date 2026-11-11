from pathlib import Path
import json
from datetime import datetime,timezone,timedelta
from mcap.reader import make_reader
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rosidl_runtime_py.convert import message_to_ordereddict

root=Path('/workspace/analysis_report/extracted/share_20261111_replay.tar')
out=Path('/workspace/restore-review-20261111/new_bag_inputs.json')
result={}
for bag in ['closed_s3_prop_replay_det','closed_s2_d14_aeb_replay_det']:
    p=next((root/bag).glob('*.mcap'))
    with p.open('rb') as f:
        reader=make_reader(f);s=reader.get_summary();st=s.statistics
        info=dict(messages=st.message_count,record_start_ns=st.message_start_time,
            record_start_kst=datetime.fromtimestamp(st.message_start_time/1e9,timezone(timedelta(hours=9))).isoformat(),
            record_end_ns=st.message_end_time,duration_ns=st.message_end_time-st.message_start_time,
            topics=[dict(topic=c.topic,type=s.schemas[c.schema_id].name,messages=st.channel_message_counts[c.id]) for c in s.channels.values()])
        wanted={'/tf_static','/ego/camera/front/camera_info','/ego/lidar/points','/ego/camera/front/image_raw','/map/route','/map/zones','/clock','/ego/state'}
        first={}
        for schema,channel,m in reader.iter_messages(topics=wanted):
            if channel.topic in first:continue
            msg=deserialize_message(m.data,get_message(schema.name))
            if channel.topic=='/ego/lidar/points':
                data=dict(header=message_to_ordereddict(msg.header),height=msg.height,width=msg.width,point_step=msg.point_step,fields=[x.name for x in msg.fields])
            elif channel.topic=='/ego/camera/front/image_raw':
                data=dict(header=message_to_ordereddict(msg.header),height=msg.height,width=msg.width,encoding=msg.encoding,bytes=len(msg.data))
            else:data=message_to_ordereddict(msg)
            first[channel.topic]=dict(log_ns=m.log_time,message=data)
            if set(first)==wanted:break
        info['first_inputs']=first;result[bag]=info
out.write_text(json.dumps(result,ensure_ascii=False,indent=2,default=lambda v:v.tolist())+'\n')
print(json.dumps({b:dict(messages=i['messages'],topics=len(i['topics']),record_start_kst=i['record_start_kst']) for b,i in result.items()},ensure_ascii=False))
