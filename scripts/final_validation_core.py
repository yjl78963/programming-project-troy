"""Pure geometry and evidence joins for final CARLA capture; no simulator control."""
import hashlib
import json
import math
from pathlib import Path

SPAN = 'after_world_tick_before_sensor_wait_to_after_control_apply'


def sha(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda: stream.read(4*1024*1024), b''):
            h.update(chunk)
    return h.hexdigest()


def cross(a,b,c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def hull(points):
    if not points or any(len(p)!=3 or not all(type(v) in (int,float) and math.isfinite(v)
                                             for v in p) for p in points):
        raise ValueError('INVALID_WORLD_CORNERS')
    points = sorted(set((p[0],p[1]) for p in points))
    if len(points)<2:
        raise ValueError('DEGENERATE_WORLD_CORNERS')
    lower, upper = [], []
    for chain, sequence in ((lower, points), (upper, reversed(points))):
        for p in sequence:
            while len(chain)>1 and cross(chain[-2],chain[-1],p)<=0:
                chain.pop()
            chain.append(p)
    return lower[:-1]+upper[:-1]


def on_segment(a,b,p):
    return abs(cross(a,b,p))<=1e-10 and all(min(a[i],b[i])-1e-10<=p[i]<=max(a[i],b[i])+1e-10 for i in (0,1))


def intersects(a,b,c,d):
    x,y,z,w = cross(a,b,c),cross(a,b,d),cross(c,d,a),cross(c,d,b)
    return ((x*y<0 and z*w<0) or on_segment(a,b,c) or on_segment(a,b,d)
            or on_segment(c,d,a) or on_segment(c,d,b))


def point_segment(p,a,b):
    dx,dy=b[0]-a[0],b[1]-a[1]
    t=max(0.,min(1.,((p[0]-a[0])*dx+(p[1]-a[1])*dy)/(dx*dx+dy*dy))) if dx or dy else 0.
    return math.hypot(p[0]-a[0]-t*dx,p[1]-a[1]-t*dy)


def inside(p,polygon):
    return len(polygon)>=3 and all(cross(a,b,p)>=-1e-10
        for a,b in zip(polygon,polygon[1:]+polygon[:1]))


def polygon_distance(first,second):
    a,b=hull(first),hull(second)
    if inside(a[0],b) or inside(b[0],a):
        return 0.
    best=math.inf
    for p,q in zip(a,a[1:]+a[:1]):
        for r,s in zip(b,b[1:]+b[:1]):
            if intersects(p,q,r,s):
                return 0.
            best=min(best,point_segment(p,r,s),point_segment(q,r,s),
                     point_segment(r,p,q),point_segment(s,p,q))
    return best


def load_receipts(path, run_id, scenario_sha256):
    with Path(path).open() as stream:
        records=[json.loads(line) for line in stream if line.strip()]
    if (len(records)<3 or records[0].get('schema')!='troy.bridge.evaluation.v1'
            or records[0].get('kind')!='metadata' or records[-1].get('kind')!='closed'):
        raise ValueError('INCOMPLETE_BRIDGE_RECEIPTS')
    meta=records[0]
    if any(r.get('run_id')!=run_id for r in records):
        raise ValueError('RECEIPT_RUN_MISMATCH')
    if (meta.get('scenario_sha256')!=scenario_sha256 or meta.get('clock')!='time.monotonic_ns'
            or meta.get('span')!=SPAN or meta.get('ego_role')!='ego_vehicle'
            or meta.get('synchronous_mode') is not True):
        raise ValueError('RECEIPT_CONTEXT_MISMATCH')
    frames={}
    for row in records[1:-1]:
        tick,stamp=row.get('tick'),row.get('stamp_ns')
        if row.get('kind')!='frame' or type(tick) is not int or type(stamp) is not int or stamp<=0:
            raise ValueError('INVALID_RECEIPT_FRAME')
        if tick in frames:
            raise ValueError('DUPLICATE_RECEIPT_TICK')
        if (abs(row.get('snapshot_ns',-1)-stamp)>1000 or row.get('pid')!=meta.get('pid')
                or row.get('span')!=SPAN
                or type(row.get('start_ns')) is not int or type(row.get('end_ns')) is not int
                or row['end_ns']<row['start_ns']):
            raise ValueError('INVALID_RECEIPT_CLOCK')
        frames[tick]=row
    if records[-1].get('frames')!=len(frames):
        raise ValueError('RECEIPT_COUNT_MISMATCH')
    return meta,frames


def project_route_s(point, route):
    best, along, offset = math.inf, None, 0.
    for a, b in zip(route, route[1:]):
        dx, dy = b[0]-a[0], b[1]-a[1]
        length = math.hypot(dx, dy)
        if length <= 1e-6:
            raise ValueError('INVALID_EVALUATION_ROUTE')
        raw = ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length
        local = max(0., min(length, raw))
        distance = (point[0]-a[0]-local*dx/length)**2+(point[1]-a[1]-local*dy/length)**2
        if distance < best:
            best, along = distance, offset+local
        offset += length
    return along


def frame_metrics(row, receipt):
    result=dict(front_clearance_m=None, processing_ns=None, geometry_covered=False,
                command_received=None,gt_visibility_frame_available=None,perception_judgment_ns=None,perception_inputs_current=None,
                ego_front_route_s=None)
    if receipt is None:
        return result
    if row['stamp_ns']!=receipt['stamp_ns'] or row['tick']!=receipt['tick']:
        raise ValueError('RECEIPT_EGO_STAMP_MISMATCH')
    begin=receipt.get('perception_judgment_start_ns');end=receipt.get('perception_judgment_end_ns')
    if begin is not None or end is not None:
        if (type(begin) is not int or type(end) is not int or not receipt['start_ns']<=begin<=end<=receipt['end_ns']):
            raise ValueError('INVALID_PERCEPTION_JUDGMENT_SPAN')
        if receipt.get('perception_inputs_current') is True and receipt['command_received'] is True:
            result['perception_judgment_ns']=end-begin
    result['perception_inputs_current']=receipt.get('perception_inputs_current')
    people=receipt['pedestrians']
    if row.get('_route_xy'):
        # Evaluation only: actual CARLA body vertices, converted to ROS map axes.
        result['ego_front_route_s'] = max(project_route_s((p[0],-p[1]),row['_route_xy'])
                                         for p in receipt['ego']['front_face'])
    if len({p['actor_id'] for p in people})!=len(people):
        raise ValueError('DUPLICATE_PEDESTRIAN_GEOMETRY')
    if people:
        result['front_clearance_m']=min(polygon_distance(receipt['ego']['front_face'],p['corners']) for p in people)
    result.update(processing_ns=receipt['end_ns']-receipt['start_ns'],geometry_covered=True,
                  command_received=receipt['command_received'],
                  gt_visibility_frame_available=receipt.get('gt_visibility_frame_available'))
    return result


def summarize(rows,events,scenario):
    if not rows:
        raise ValueError('NO_EGO_SAMPLES')
    for previous,current in zip(rows,rows[1:]):
        if current['tick']!=previous['tick']+1 or current['stamp_ns']<=previous['stamp_ns']:
            raise ValueError('EGO_GAP_DUPLICATE_OR_REWIND')
    indexed={r['tick']:r for r in rows}
    for event in events:
        if event['tick'] not in indexed or indexed[event['tick']]['stamp_ns']!=event['stamp_ns']:
            raise ValueError('EVENT_WITHOUT_MATCHING_EGO')
    starts=[e for e in events if e['event']=='scenario_start']
    finishes=[e for e in events if e['event']=='route_finished']
    if len(starts)!=1 or len(finishes)>1:
        raise ValueError('MISSING_START_OR_MULTIPLE_RUNS')
    first=starts[0]['tick'];last=finishes[0]['tick'] if finishes else rows[-1]['tick']
    if last<first:
        raise ValueError('FINISH_BEFORE_START')
    selected=[r for r in rows if first<=r['tick']<=last]
    school=lambda r:any(z['type']=='SCHOOL_ZONE' and z['s_start']<=r['route_s']<z['s_end']
                         for z in scenario.get('zones',[]))
    school_rows=[r for r in selected if school(r)]
    timings=[r['processing_ns']/1e6 for r in selected if r.get('processing_ns') is not None]
    all_timing=len(timings)==len(selected)
    stops=[];group=[]
    for r in selected+[None]:
        if r is not None and abs(r['speed'])<=.1:
            group.append(r)
        else:
            if len(group)>1 and group[-1]['stamp_ns']-group[0]['stamp_ns']>=500_000_000:
                values=[x.get('front_clearance_m') for x in group]
                stops.append(dict(start_tick=group[0]['tick'],end_tick=group[-1]['tick'],
                    clearance_m=min(values) if all(v is not None for v in values) else None))
            group=[]
    collisions=[e for e in events if e['event']=='collision']
    stop_clearances=[g['clearance_m'] for g in stops]
    school_duration=(school_rows[-1]['stamp_ns']-school_rows[0]['stamp_ns'])/1e9 if (
        school_rows and any(r['route_s']>=max(z['s_end'] for z in scenario['zones']
                  if z['type']=='SCHOOL_ZONE') for r in selected)) else None
    decision_times=[r['perception_judgment_ns']/1e6 for r in selected if r.get('perception_judgment_ns') is not None]
    decision_complete=len(decision_times)==len(selected)
    return dict(schema='troy.final.evaluation.v1',route_finished=bool(finishes),
        samples=len(selected),start_tick=first,end_tick=last,
        traversal_time_s=(selected[-1]['stamp_ns']-selected[0]['stamp_ns'])/1e9 if finishes else None,
        school_observed_duration_s=school_duration,
        school_speed_over_30_ticks=[r['tick'] for r in school_rows if r['speed']*3.6>30.],
        max_deceleration_mps2=max(max(0.,-r['accel']) for r in selected),
        collision_observed=bool(collisions),collision_events=collisions,
        stop_intervals=stops,
        minimum_stop_front_clearance_m=min(stop_clearances) if stops and all(v is not None for v in stop_clearances) else None,
        bridge_cycle_mean_ms=sum(timings)/len(timings) if all_timing else None,
        bridge_cycle_p95_ms=sorted(timings)[math.ceil(.95*len(timings))-1] if all_timing else None,
        bridge_cycle_over_50ms_ticks=[r['tick'] for r in selected if r.get('processing_ns') is not None and r['processing_ns']>50_000_000],
        geometry_missing_ticks=[r['tick'] for r in selected if not r.get('geometry_covered')],
        command_timeout_ticks=[r['tick'] for r in selected if r.get('command_received') is False],
        perception_judgment_max_ms=max(decision_times) if decision_complete else None,
        perception_judgment_p95_ms=sorted(decision_times)[math.ceil(.95*len(decision_times))-1] if decision_complete else None,
        perception_judgment_all_frames_covered=decision_complete,
        perception_judgment_missing_ticks=[r['tick'] for r in selected if r.get('perception_judgment_ns') is None],
        perception_judgment_scope='Same bridge PID/monotonic: before publishing current sensor messages to matching judgment response; includes DDS/serialization/inference/Fusion/Risk/Supervisor, excludes sensor wait and control apply. Not CPU time.',
        processing_span=SPAN,
        processing_scope='End-to-end bridge cycle including sensor wait, DDS, inference/judgment wait and control apply; excludes world.tick, evaluation IO and pacing. Not CPU time.',
        clearance_definition='Shortest planar distance between actual front bounding-box face and all pedestrian bounding-box footprints; overlap=0. CARLA collision events remain separate.',
        collision_log_complete=None,scenario_passed=None,
        qualification='Capture metrics only. Missing collision events do not independently establish complete collision logging; no automatic scenario PASS.')
