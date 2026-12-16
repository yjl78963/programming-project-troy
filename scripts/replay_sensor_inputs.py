"""Join recorded sensor CDR by identical ego tick/stamp; verify static context evidence."""
import hashlib
import json
import math
from pathlib import Path
import subprocess

from replay_recorded_recovery import records, source_files, digest, ns

SENSORS={'/ego/lidar/points','/ego/camera/front/image_raw',
         '/ego/camera/front/camera_info','/tf','/tf_static','/clock','/map/route','/map/zones'}


def merge_sensor_bags(db, paths, primary_hashes, ledger_path):
    """Require identical decoded ego witnesses; never import old objects or decisions.

    CDR alignment padding is not data and may differ across recorders. Compare
    every decoded EgoState field while retaining the original sensor CDR bytes.
    """
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    primary={tick:(stamp,bytes(data),log) for log,stamp,tick,data in db.execute(
        "select log_ns,stamp_ns,tick,data from inputs where topic='/ego/state'")}
    primary_ego={tick:deserialize_message(v[1],get_message('pp_msgs/msg/EgoState')) for tick,v in primary.items()}
    by_stamp={v[0]:(tick,*v) for tick,v in primary.items()}
    hashes={};reports=[];ledger=[]
    for path in paths:
        files=source_files(path);before={str(p):digest(p) for p in files}
        if set(before.values())&set(primary_hashes.values()):
            raise ValueError('COMPANION_REPEATS_PRIMARY')
        witnesses={}
        for topic,kind,data,log in records(files,{'/ego/state'}):
            e=deserialize_message(data,get_message(kind));tick=int(e.tick);stamp=ns(e.header.stamp)
            if tick not in primary:continue
            if stamp!=primary[tick][0]:raise ValueError('COMPANION_EGO_TICK_STAMP_MISMATCH:'+str(tick))
            if e!=primary_ego[tick]:raise ValueError('COMPANION_EGO_CONTENT_MISMATCH:'+str(tick))
            witnesses[stamp]=tick
        if not witnesses:raise ValueError('COMPANION_HAS_NO_IDENTICAL_EGO_WITNESS:'+str(path))
        added=0;duplicates=0;outside=0
        for topic,kind,data,log in records(files,SENSORS):
            m=deserialize_message(data,get_message(kind))
            stamp=(ns(m.clock) if topic=='/clock' else ns(m.header.stamp) if hasattr(m,'header')
                   else max((ns(t.header.stamp) for t in m.transforms),default=0))
            constant=topic in {'/tf_static','/map/route','/map/zones'}
            if not constant and stamp not in witnesses:outside+=1;continue
            tick=witnesses.get(stamp)
            prior=list(db.execute('select kind,data from inputs where topic=? and stamp_ns=?',(topic,stamp)))
            if any(k!=kind for k,b in prior):raise ValueError('COMPANION_TOPIC_TYPE_MISMATCH:'+topic)
            if any(bytes(b)==bytes(data) or deserialize_message(b,get_message(k))==m for k,b in prior):
                duplicates+=1;continue
            if prior:raise ValueError('COMPANION_CONFLICTING_SENSOR_FRAME:'+topic+':'+str(stamp))
            indexed_log=min(v[2] for v in primary.values()) if constant else by_stamp[stamp][3]
            db.execute('insert into inputs(topic,kind,log_ns,stamp_ns,tick,data) values(?,?,?,?,?,?)',
                (topic,kind,indexed_log,stamp,None,bytes(data)))
            ledger.append(dict(bag=str(path),topic=topic,tick=tick,stamp_ns=stamp,
                original_log_ns=log,replay_index_log_ns=indexed_log,cdr_sha256=hashlib.sha256(data).hexdigest()))
            added+=1
        for p,h in before.items():
            if digest(Path(p))!=h:raise ValueError('COMPANION_SOURCE_MUTATED:'+p)
        hashes.update(before);reports.append(dict(bag=str(path),source_sha256=before,
            identical_ego_witnesses=len(witnesses),first_witness_tick=min(witnesses.values()),
            last_witness_tick=max(witnesses.values()),sensor_messages_added=added,
            identical_messages_deduplicated=duplicates,nonmatching_sensor_stamps_skipped=outside))
    db.commit();ledger_path.write_text(json.dumps(ledger,indent=2)+'\n')
    counts=dict(db.execute('select topic,count(*) from inputs group by topic'))
    types={topic:kind for topic,kind in db.execute('select distinct topic,kind from inputs')}
    return counts,types,hashes,reports


def flatten(mapping,prefix=''):
    out={}
    for key,value in mapping.items():
        name=prefix+key
        if isinstance(value,dict):out.update(flatten(value,name+'.'))
        else:out[name]=value
    return out


def capture_identity(path,input_hashes):
    """A new capture keeps its own ID/version; it never updates the old-run verdict."""
    path=Path(path).resolve();m=json.loads(path.read_text())
    if m.get('schema')!='troy.aeb14.capture.v1' or m.get('status')!='recorded_pending_replay':
        raise ValueError('CAPTURE_MANIFEST_NOT_A_COMPLETED_RECORDING')
    if not set(input_hashes.values())<=set(m.get('bag_files_sha256',{}).values()):
        raise ValueError('CAPTURE_MANIFEST_BAG_HASH_MISMATCH')
    return dict(run_id=m['run_id'],control_commit=m['control_commit'],trial_commit=m['trial_commit'],
        recording_started_at_utc=m['recording_started_at_utc'],recording_finished_at_utc=m['recording_finished_at_utc'],
        capture_manifest_sha256=digest(path),original_audit_verdict_updated=False)


def visible_window(files):
    """Use single-walker GT only to select evaluation ticks, never node inputs."""
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    ids=set();ticks=[]
    for topic,kind,data,log in records(files,{'/sim/gt/actors'}):
        m=deserialize_message(data,get_message(kind))
        actors=[a for a in m.actors if a.type=='walker' and a.carla_id>0]
        ids.update(a.carla_id for a in actors)
        if any(a.visible_pixels>0 for a in actors):ticks.append(int(m.tick))
    if len(ids)!=1 or not ticks:raise ValueError('EXPLICIT_VISIBLE_WINDOW_REQUIRED: no unique visible walker GT')
    return min(ticks),max(ticks),dict(actor_id=next(iter(ids)),visible_ticks=len(set(ticks)),
        basis='Recorded single-walker visible_pixels>0 envelope; GT used for evaluation window only')


def verified_sensor_context(path, input_hashes, root):
    """Hash bindings check supplied contemporaneous evidence, not inferred defaults.

    A JSON label alone is insufficient: require the actual ROS parameter dump,
    an additional same-run evidence file, bag hashes, and the pinned config bytes.
    The operator must establish that the supplied evidence belongs to that run.
    """
    import yaml
    from geometry_msgs.msg import TransformStamped,Quaternion
    from tf2_msgs.msg import TFMessage
    from sensor_msgs.msg import CameraInfo
    path=Path(path).resolve();proof=json.loads(path.read_text());base=path.parent
    if proof.get('schema')!='troy.verified-sensor-context.v1' or not proof.get('run_id'):
        raise ValueError('INVALID_SENSOR_EVIDENCE_SCHEMA')
    bound=set(proof.get('bound_bag_sha256',[]))&set(input_hashes.values())
    if not bound:raise ValueError('SENSOR_EVIDENCE_NOT_BOUND_TO_INPUT_BAG')
    def checked(entry):
        p=(base/entry['path']).resolve()
        if digest(p)!=entry['sha256']:raise ValueError('SENSOR_EVIDENCE_FILE_HASH_MISMATCH:'+p.name)
        return p
    params_path=checked(proof['sensor_parameters'])
    evidence=proof.get('recording_evidence',[])
    if not evidence:raise ValueError('CONTEMPORANEOUS_SENSOR_EVIDENCE_REQUIRED')
    for entry in evidence:
        if not entry.get('description'):raise ValueError('SENSOR_EVIDENCE_DESCRIPTION_REQUIRED')
        if checked(entry)==params_path:raise ValueError('PARAMETERS_ALONE_DO_NOT_ESTABLISH_RUN')
    config=proof['configuration']
    if len(config['commit'])!=40 or any(c not in '0123456789abcdef' for c in config['commit']):
        raise ValueError('SENSOR_CONFIG_COMMIT_MUST_BE_FULL_SHA')
    raw=subprocess.check_output(['git','show',config['commit']+':'+config['path']],cwd=root)
    if hashlib.sha256(raw).hexdigest()!=config['sha256']:raise ValueError('PINNED_SENSOR_CONFIG_HASH_MISMATCH')
    expected=flatten(yaml.safe_load(raw)['carla_bridge']['ros__parameters'])
    dumped=yaml.safe_load(params_path.read_text())
    node=dumped.get('/carla_bridge',dumped.get('carla_bridge'))
    if node is None:raise ValueError('RECORDED_CARLA_BRIDGE_PARAMETERS_MISSING')
    observed=flatten(node['ros__parameters'])
    needed={k:v for k,v in expected.items() if k.startswith(('camera_front.','lidar_top.'))}
    if not needed or any(k not in observed or observed[k]!=v for k,v in needed.items()):
        raise ValueError('RECORDED_SENSOR_PARAMETERS_DIFFER_FROM_PINNED_CONFIG')
    def quaternion(r,p,y):
        cr,sr=math.cos(r/2),math.sin(r/2);cp,sp=math.cos(p/2),math.sin(p/2);cy,sy=math.cos(y/2),math.sin(y/2)
        return Quaternion(x=sr*cp*cy-cr*sp*sy,y=cr*sp*cy+sr*cp*sy,z=cr*cp*sy-sr*sp*cy,w=cr*cp*cy+sr*sp*sy)
    tfs=[]
    for child in ('camera_front','lidar_top'):
        t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id=child
        for axis in ('x','y','z'):setattr(t.transform.translation,axis,float(observed[child+'.'+axis]))
        t.transform.rotation=quaternion(*(math.radians(observed[child+'.'+k]) for k in ('roll','pitch','yaw')));tfs.append(t)
    t=TransformStamped();t.header.frame_id='camera_front';t.child_frame_id='camera_front_optical'
    t.transform.rotation=quaternion(-math.pi/2,0.,-math.pi/2);tfs.append(t)
    w,h=int(observed['camera_front.width']),int(observed['camera_front.height']);fov=float(observed['camera_front.fov'])
    if w<=0 or h<=0 or not 0<fov<180:raise ValueError('INVALID_RECORDED_CAMERA_PARAMETERS')
    f=w/(2*math.tan(math.radians(fov)/2));ci=CameraInfo();ci.header.frame_id='camera_front_optical'
    ci.width=w;ci.height=h;ci.distortion_model='plumb_bob';ci.d=[0.]*5
    ci.k=[f,0.,w/2,0.,f,h/2,0.,0.,1.];ci.r=[1.,0.,0.,0.,1.,0.,0.,0.,1.]
    ci.p=[f,0.,w/2,0.,0.,f,h/2,0.,0.,0.,1.,0.]
    return {'/tf_static':TFMessage(transforms=tfs),'/ego/camera/front/camera_info':ci},dict(
        evidence_path=str(path),evidence_sha256=digest(path),run_id=proof['run_id'],bound_bag_sha256=sorted(bound),
        configuration=config,sensor_parameters=proof['sensor_parameters'],recording_evidence=evidence,
        frames=['base_link','lidar_top','camera_front','camera_front_optical'],verified_parameters=needed,
        static_constants_reconstructed=True,sensor_measurements_created=False,
        provenance_limit='File/hash/config consistency checked; contemporaneous evidence supplied by recording operator.')
