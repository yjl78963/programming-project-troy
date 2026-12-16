#!/usr/bin/env python3
"""D45 audit saved D44 output rejections, predecessor overlap and clock timing."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
import tempfile
import hashlib
from html import escape
import math

ROOT=Path(__file__).resolve().parents[1]
RECEIVER=('before_ground_ms','ground_provider_ms','prepare_to_core_ms','core_update_ms','after_core_ms')
PARTS=('send_lateness_ms','outside_receiver_ms')+RECEIVER
READINESS_PARTS=('send_lateness_ms','send_to_ego_ms','ego_to_first_drain_ms','inputs_after_first_drain_ms','ready_to_ground_ms')+RECEIVER[1:]+('receiver_end_to_feedback_ms',)
TIMES=('send_lateness_ms','bundle_publish_ms','sender_to_feedback_ms','scheduled_to_feedback_ms','fusion_ego_to_result_ms','queue_delay_ms')
CPU=('final_drain_wall_ms','final_drain_thread_cpu_ms','ground_thread_cpu_ms')


def require(ok,reason):
    if not ok:raise ValueError(reason)


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def read(path):
    def invalid(value):raise ValueError('NONFINITE_JSON:'+value)
    return json.loads(Path(path).read_text(),parse_constant=invalid)


def finite(value):return type(value) in (int,float) and math.isfinite(value) and value>=0


def close(a,b):return abs(a-b)<1e-6


def stats(values):
    values=sorted(values);n=len(values)
    def percentile(q):
        x=(n-1)*q;i=int(x);return values[i]+(values[min(i+1,n-1)]-values[i])*(x-i)
    return dict(samples=n,median_ms=percentile(.5) if n else None,p95_ms=percentile(.95) if n else None,max_ms=max(values) if n else None,over_50ms_samples=sum(v>50 for v in values))


def table(headers,rows):
    fmt=lambda x:f'{x:.3f}' if type(x) is float else '—' if x is None else str(x)
    return '<table border="1" cellpadding="5"><tr>'+''.join('<th>'+escape(x)+'</th>' for x in headers)+'</tr>'+''.join('<tr>'+''.join('<td>'+escape(fmt(x))+'</td>' for x in row)+'</tr>' for row in rows)+'</table>'

MODES=('best_effort','reliable')
DEADLINES={'COMPUTE_DEADLINE','GROUND_PROVIDER:COMPUTE_DEADLINE','STREAM_RECEIPT_EXPIRED'}
SAFE=DEADLINES|{'STREAM_SUPERSEDED_MISSING_INPUT','STREAM_QUEUE_FULL','EGO_STAMP_STALE'}
QOS={'history','depth','reliability','durability','lifespan','deadline','liveliness','liveliness_lease_duration','avoid_ros_namespace_conventions'}


def same(actual,expected,reason):
    require(set(actual)==set(expected) and all(actual[k] is None if v is None else type(actual[k]) in (int,float) and close(actual[k],v) for k,v in expected.items()),reason)


def load(folder):
    path=folder/'summary.json';m=read(path);runner=ROOT/'scripts/compare_fusion_clock_qos.py';node=ROOT/'src/pp_tracking/pp_tracking/fusion_clock_qos_node.py'
    require(m.get('status')=='complete' and m.get('runner_sha256')==sha(runner),'D44_BASELINE_CHANGED')
    watched=dict(m['input_sha256']);require(all(watched.get(str(p))==sha(p) for p in (runner,node)),'D44_SOURCE_NOT_LOCKED')
    require(all(sha(p)==h for p,h in watched.items()),'D44_INPUT_CHANGED')
    prior=[Path(p) for p in watched if Path(p).name=='summary.json' and Path(p).parent.name.startswith('fusion_clock_retry_')]
    require(len(prior)==1,'D43_REFERENCE_AMBIGUOUS');old=read(prior[0]);chain=dict(old['input_sha256'])
    require(old.get('status')=='complete' and old.get('runner_sha256')==sha(ROOT/'scripts/compare_fusion_clock_retry.py'),'D43_BASELINE_CHANGED')
    chain.update({str(p):sha(p) for p in (prior[0],runner,node)});require(chain==watched,'D44_SOURCE_CHAIN_CHANGED')
    for p in (path,Path(__file__).resolve()):watched[str(p)]=sha(p)
    return m,watched


def checked(r,omitted):
    require(r['points_omitted'] is omitted and all(type(r[k]) is bool for k in ('matched','safe_rejected','ground_available','profile_complete','readiness_complete','clock_observation_complete','clock_delivery_complete','exact_clock_seen','deadline_payload_cleared')),'FRAME_FLAGS_CHANGED')
    require(all(finite(r[k]) for k in TIMES) and close(r['scheduled_to_feedback_ms'],r['send_lateness_ms']+r['sender_to_feedback_ms']),'FRAME_TIME_INVALID')
    safe=r['safe_rejected'];require((safe and not r['matched'] and not r['ground_available'] and (r['reason'] in SAFE or r['reason'].startswith('WAIT_'))) or (not omitted and r['matched'] and not safe and r['max_numeric_difference']==0),'RESULT_CLASS_CHANGED')
    require(r['frame_group']=='input_rejected' if safe else r['frame_group'] in ('ground_unavailable','no_detections','detections_present') and (r['frame_group']=='ground_unavailable') is (not r['ground_available']),'FRAME_GROUP_CHANGED')
    require(not omitted or safe,'OMISSION_NOT_REJECTED');require(r['deadline_payload_cleared'] is (r['reason'] in DEADLINES),'DEADLINE_FLAG_CHANGED')
    c=r['cache_retention'];require(c['policy']=='protected12' and c['limit']==12 and c['active_evictions']==c['queued_evictions']==0 and set(c['peaks'])=={'image','info','points','detections'} and all(type(v) is int and 0<=v<=12 for v in c['peaks'].values()),'CACHE_PROTECTION_CHANGED')
    c=r['input_feedback_counts'];require(set(c)=={'generated','sent','suppressed','priming_sent','stream_sent'} and all(type(v) is int and v>=0 for v in c.values()) and c['priming_sent']==4 and c['suppressed']==0 and c['generated']==c['sent']==c['priming_sent']+c['stream_sent'],'FEEDBACK_COUNTS_CHANGED')
    t=r['readiness_trace'];require(t['version']=='pp_fusion_readiness_profile_v1' and (t['tick'],t['stamp_ns'])==(r['tick'],r['stamp_ns']),'READINESS_FRAME_CHANGED')
    require(all(isinstance(k,str) and k and type(v) is int and v>0 for k,v in t['wait_observations'].items()),'WAIT_COUNTER_INVALID')
    d=r['clock_delivery'];require(all(type(d[k]) is int and d[k]>=0 for k in ('messages','stamp_changes')) and d['stamp_changes']<=d['messages'] and r['exact_clock_seen'] is (d['target'] is not None),'CLOCK_DELIVERY_CHANGED')
    for key in ('target','observed'):
        v=d[key]
        if v is not None:require(all(type(v[k]) is int and v[k]>0 for k in ('stamp_ns','received_ns','applied_ns')) and v['received_ns']<=v['applied_ns'] and (key!='target' or v['stamp_ns']==r['stamp_ns']),'CLOCK_RECEIPT_INVALID')
    u=r['clock_update_stats'];require(all(type(u[k]) is int and u[k]>=0 for k in ('signals','guard_callbacks','retry_calls')) and u['retry_calls']<=u['guard_callbacks'],'CLOCK_COUNTER_INVALID')
    if not r['profile_complete']:
        require(safe and r['partition'] is None and not r['readiness_complete'] and r['readiness_partition'] is None and not r['clock_observation_complete'] and not r['clock_delivery_complete'],'INCOMPLETE_PROFILE_CHANGED');return
    require(not omitted and r['readiness_complete'] and r['clock_observation_complete'] and r['clock_delivery_complete'],'PROFILE_FLAGS_CHANGED')
    trace=r['receiver_trace'];p=r['partition'];parts=r['readiness_partition']
    require(trace['complete'] and (trace['tick'],trace['stamp_ns'])==(r['tick'],r['stamp_ns']) and set(p)==set(PARTS) and set(trace['parts'])==set(RECEIVER) and set(parts)==set(READINESS_PARTS),'TRACE_KEYS_CHANGED')
    require(all(finite(v) for v in (*p.values(),*parts.values(),trace['total_ms'],trace['accounting_error_ms'])) and trace['accounting_error_ms']<1e-6 and close(sum(trace['parts'].values()),trace['total_ms']) and all(close(p[k],trace['parts'][k]) for k in RECEIVER) and close(sum(p.values()),r['scheduled_to_feedback_ms']) and close(p['outside_receiver_ms'],r['sender_to_feedback_ms']-trace['total_ms']),'TRACE_ACCOUNTING_CHANGED')
    ready=t['inputs_ready_ns'];start,drain,ground=(t[k] for k in ('ego_start_ns','first_drain_ns','ground_start_ns'))
    require(set(ready)=={'image','info','points','detections'} and all(type(v) is int and v>0 for v in (start,drain,ground,*ready.values())),'READINESS_STAMP_INVALID')
    available=max(drain,*ready.values());end=start+round(trace['total_ms']*1e6);feedback=end+round(parts['receiver_end_to_feedback_ms']*1e6);sent=feedback-round(r['sender_to_feedback_ms']*1e6)
    require(sent<=start<=drain<=available<=ground<=end<=feedback,'READINESS_ORDER_CHANGED')
    expected=dict(send_lateness_ms=r['send_lateness_ms'],send_to_ego_ms=(start-sent)/1e6,ego_to_first_drain_ms=(drain-start)/1e6,inputs_after_first_drain_ms=(available-drain)/1e6,ready_to_ground_ms=(ground-available)/1e6,**{k:p[k] for k in RECEIVER[1:]},receiver_end_to_feedback_ms=parts['receiver_end_to_feedback_ms'])
    require(all(close(parts[k],v) for k,v in expected.items()) and close(sum(parts.values()),r['scheduled_to_feedback_ms']) and close(parts['send_to_ego_ms']+parts['receiver_end_to_feedback_ms'],p['outside_receiver_ms']),'READINESS_ACCOUNTING_CHANGED')
    require(r['readiness_largest']==max(parts,key=parts.get) and r['largest_measured_interval']==max(p,key=p.get),'LARGEST_INTERVAL_CHANGED')
    require(set(r['cpu'])==set(CPU) and all(finite(v) for v in r['cpu'].values()),'CPU_OBSERVATION_INVALID')
    require(set(r['input_callbacks'])=={'image','info','points','detections'} and all(finite(v[k]) for v in r['input_callbacks'].values() for k in ('wall_ms','thread_cpu_ms')) and all(finite(v) for v in r['ground_model_phase_ms'].values()) and (r['point_prepare_ms'] is None or finite(r['point_prepare_ms'])),'NESTED_OBSERVATION_INVALID')
    sample=r['clock_samples'];first=sample['first_reached'];receipt=d['observed']
    require(type(sample['samples']) is int and sample['samples']>0 and first and receipt and receipt['stamp_ns']==first['ros_stamp_ns']>=r['stamp_ns'] and receipt['applied_ns']<=first['monotonic_ns']<=ground and close(r['clock_to_ground_ms'],(ground-first['monotonic_ns'])/1e6),'CLOCK_CORRELATION_CHANGED')
    if r['deadline_payload_cleared']:require(safe and r['point_prepare_ms'] is None and r['ground_model_phase_ms']=={},'EXPIRED_SUMMARY_PAYLOAD_REMAINS')


def observed(r,previous):
    if not r['readiness_complete']:return {}
    t=r['readiness_trace'];p=r['readiness_partition'];start,drain,ground=(t[k] for k in ('ego_start_ns','first_drain_ns','ground_start_ns'));ready=max(drain,*t['inputs_ready_ns'].values());d=r['clock_delivery']['observed'];sample=r['clock_samples']['first_reached']
    overlap=None
    if previous is not None and previous['readiness_complete']:
        end=previous['readiness_trace']['ego_start_ns']+round(previous['receiver_trace']['total_ms']*1e6)
        overlap=max(0,min(drain,end)-max(start,previous['readiness_trace']['ego_start_ns']))/1e6
    return dict(predecessor_overlap_ms=overlap,after_predecessor_ms=p['ego_to_first_drain_ms']-overlap if overlap is not None else None,
        ground_entry_age_ms=(ground-start)/1e6,remaining_400ms_at_ground_ms=400-(ground-start)/1e6,
        clock_ahead_ms=(sample['ros_stamp_ns']-r['stamp_ns'])/1e6,clock_apply_after_ready_ms=max(0,d['applied_ns']-ready)/1e6,
        clock_observation_after_apply_ms=(sample['monotonic_ns']-d['applied_ns'])/1e6,
        ground_wall_minus_thread_cpu_ms=p['ground_provider_ms']-r['cpu']['ground_thread_cpu_ms'],final_drain_wall_minus_thread_cpu_ms=r['cpu']['final_drain_wall_ms']-r['cpu']['final_drain_thread_cpu_ms'])


def analyze(m):
    require(m['status']=='complete' and m.get('child_processes_cleaned') and m.get('per_frame_result_wait') is False and m.get('input_feedback_policy')=='all' and m.get('clock_retry_mode')=='retry','D44_SETUP_CHANGED')
    n=len(m['run_orders']);order=[list(MODES if i%2==0 else reversed(MODES)) for i in range(n)]
    require(1<=n<=3 and m['run_orders']==order and [(v['repeat'],v['mode']) for v in m['runs']]==[(i+1,k) for i,o in enumerate(order) for k in o],'D44_RUN_ORDER_CHANGED')
    flat=[];rounds=[];reference=None;expected_output={};expected_state={}
    for run in m['runs']:
        require(set(run['cases'])=={'recording_20hz','synthetic_missing_points'},'D44_CASE_MISSING');mode=run['mode']
        for name,case in run['cases'].items():
            rows=case['rows'];c=case['coverage'];fault=name=='synthetic_missing_points';keys=[(r['tick'],r['stamp_ns']) for r in rows]
            require(rows and (not fault or len(rows)==20) and keys==sorted(set(keys)) and all(type(t) is int and t>=0 and type(s) is int and s>0 for t,s in keys),'FRAME_ORDER_CHANGED')
            require(case['status']=='complete' and case['child_processes_cleaned'] and c['input_frames']==c['results_received']==len(rows) and all(c[k]==0 for k in ('missing_results','normal_object_messages','duplicate_results','input_retransmissions')),'D44_CASE_INCOMPLETE')
            old,new=case['clock_original_qos'],case['clock_selected_qos'];require(set(old)==set(new)==QOS and old['depth']==new['depth']==1 and old['reliability']=='BEST_EFFORT' and new['reliability']==('RELIABLE' if mode=='reliable' else 'BEST_EFFORT') and all(new[k]==v for k,v in old.items() if k!='reliability'),'QOS_FACTOR_CHANGED')
            for i,r in enumerate(rows):checked(r,fault and i in (4,9,14))
            count=dict(D32_outputs_matched=sum(r['matched'] for r in rows),normal_frames_rejected=sum(r['safe_rejected'] and not r['points_omitted'] for r in rows),ground_available=sum(r['ground_available'] for r in rows),omitted_points=sum(r['points_omitted'] for r in rows),omitted_frames_rejected=sum(r['points_omitted'] and r['safe_rejected'] for r in rows),exact_target_clock_seen_frames=sum(r['exact_clock_seen'] for r in rows))
            count.update({k:sum(r[f] for r in rows) for k,f in (('profiled_frames','profile_complete'),('readiness_profiled_frames','readiness_complete'),('clock_observed_frames','clock_observation_complete'),('clock_delivery_profiled_frames','clock_delivery_complete'))})
            require(all(c[k]==v for k,v in count.items()),'D44_COVERAGE_CHANGED')
            for k in TIMES:same(case['timings'][k],stats([r[k] for r in rows if not r['points_omitted']]),'D44_TIMING_CHANGED')
            if fault:continue
            require(reference is None or keys==reference,'CROSS_RUN_FRAME_ORDER_CHANGED');reference=keys
            for i,r in enumerate(rows):flat.append(dict(r,repeat=run['repeat'],mode=mode,audit=observed(r,rows[i-1] if i else None)))
        normal=run['cases']['recording_20hz'];fault=run['cases']['synthetic_missing_points'];c=normal['coverage'];f=fault['coverage']
        preserved=c['D32_outputs_matched']==c['readiness_profiled_frames']==c['clock_observed_frames']==c['clock_delivery_profiled_frames']==c['input_frames'] and c['normal_frames_rejected']==0 and f['D32_outputs_matched']==f['clock_delivery_profiled_frames']==17 and f['omitted_frames_rejected']==3
        ready=c['D32_outputs_matched']==c['input_frames'] and c['normal_frames_rejected']==0 and normal['recording_send_span_s']>=2 and normal['timings']['send_lateness_ms']['max_ms']<=10 and normal['timings']['scheduled_to_feedback_ms']['over_50ms_samples']==0 and f['D32_outputs_matched']==17 and f['omitted_frames_rejected']==3
        state='READY_RECORDED_FUSION_20HZ' if ready else 'NOT_READY_RECORDED_FUSION_20HZ'
        require(run['outputs_preserved'] is preserved and run['stream_status']==state,'D44_RUN_STATUS_CHANGED')
        rounds.append(dict(repeat=run['repeat'],mode=mode,frames=c['input_frames'],matched=c['D32_outputs_matched'],rejected=c['normal_frames_rejected'],total=normal['timings']['scheduled_to_feedback_ms'],fault_matched=f['D32_outputs_matched'],fault_rejected=f['omitted_frames_rejected'],outputs_preserved=preserved,stream_status=state))
    modes={}
    for mode in MODES:
        rows=[r for r in flat if r['mode']==mode];profile=[r for r in rows if r['readiness_complete']];late=[r for r in rows if r['scheduled_to_feedback_ms']>50];queued=[r for r in profile if r['readiness_partition']['ego_to_first_drain_ms']>=10]
        for k in READINESS_PARTS:same(m['phase_timings'][mode][k],stats([r['readiness_partition'][k] for r in profile]),'D44_PHASE_TIMING_CHANGED')
        expected_output[mode]='RECORDED_OUTPUTS_PRESERVED' if all(v['outputs_preserved'] for v in rounds if v['mode']==mode) else 'OUTPUT_LOSS_REMAINS';expected_state[mode]='READY_RECORDED_FUSION_20HZ' if all(v['stream_status']=='READY_RECORDED_FUSION_20HZ' for v in rounds if v['mode']==mode) else 'NOT_READY_RECORDED_FUSION_20HZ'
        modes[mode]=dict(frames=len(rows),matched=sum(r['matched'] for r in rows),rejected=sum(r['safe_rejected'] for r in rows),late_frames=len(late),late_profiled_frames=sum(r['readiness_complete'] for r in late),late_largest=dict(Counter(r['readiness_largest'] for r in late if r['readiness_complete'])),rejection_reasons=dict(Counter(r['reason'] for r in rows if not r['matched'])),first_drain_at_least_10ms=len(queued),queue_without_predecessor=sum(r['audit']['predecessor_overlap_ms'] is None for r in queued),predecessor_overlap_at_least_95pct=sum(r['audit']['predecessor_overlap_ms'] is not None and r['audit']['predecessor_overlap_ms']>=.95*r['readiness_partition']['ego_to_first_drain_ms'] for r in queued),ready_at_least_10ms=sum(r['readiness_partition']['ready_to_ground_ms']>=10 for r in profile),total=stats([r['scheduled_to_feedback_ms'] for r in rows]))
    require(m['output_status']==expected_output and m['stream_status']==expected_state,'D44_TOP_STATUS_CHANGED')
    return dict(rounds=rounds,modes=modes),flat


def emit_report(meta,report,rows,out):
    focus=[r for r in rows if r['scheduled_to_feedback_ms']>50 or not r['matched']];details=[]
    for r in focus:
        group=[v for v in rows if (v['repeat'],v['mode'])==(r['repeat'],r['mode'])];i=next(i for i,v in enumerate(group) if v['tick']==r['tick'] and v['stamp_ns']==r['stamp_ns'])
        neighbors=[dict(repeat=v['repeat'],mode=v['mode'],tick=v['tick'],stamp_ns=v['stamp_ns'],reason=v['reason'],total_ms=v['scheduled_to_feedback_ms'],readiness_partition=v['readiness_partition'],audit=v['audit']) for v in group[max(0,i-2):i+3]]
        details.append(dict(r,neighbors=neighbors))
    rejected=[r for r in details if not r['matched']]
    page='<!doctype html><meta charset="utf-8"><title>D45 clock QoS 대기열·기한 분석</title><h1>D45 clock QoS 대기열·기한 분석</h1>'
    page+='<p>저장된 D44 원본 전체·별도 누락 시험과 기존 출력/READY 판정을 재검사합니다. 새 ROS 재생·정책 변경·기한 연장은 없습니다. 거부도 전체 지연 통계에 포함하며 의미 일치 출력으로 세지 않습니다.</p>'
    page+=table(('QoS','기존 출력 보존 판정','기존 READY 판정'),[(k,meta['output_status'][k],meta['stream_status'][k]) for k in MODES])
    page+=table(('회차','QoS','일치/입력','거부','p95 ms','최대 ms','50ms 초과','누락 거부/3','복구/17','기존 판정'),[(v['repeat'],v['mode'],str(v['matched'])+'/'+str(v['frames']),v['rejected'],v['total']['p95_ms'],v['total']['max_ms'],v['total']['over_50ms_samples'],v['fault_rejected'],v['fault_matched'],v['stream_status']) for v in report['rounds']])
    page+=table(('QoS','초과','초과 중 계측','초과 최대 구간','첫 drain 10ms 이상','선행 결과 구간과 95% 이상 중첩','선행 계측 없음','준비 후 10ms 이상'),[(k,v['late_frames'],v['late_profiled_frames'],json.dumps(v['late_largest']),v['first_drain_at_least_10ms'],v['predecessor_overlap_at_least_95pct'],v['queue_without_predecessor'],v['ready_at_least_10ms']) for k,v in report['modes'].items()])
    page+='<p>중첩은 현재 Ego 수신부터 첫 drain까지 구간과 바로 앞 프레임의 수신→수신 trace 끝 구간이 겹친 시간입니다. 실제 queue 전용 대기나 CPU 점유를 확정하지 않으며 실행/방식 경계를 넘지 않습니다. 10ms·95%는 설명용 경계이며 READY 기준이 아닙니다.</p><h2>원본 거부 프레임</h2>'
    page+=table(('회차','QoS','tick','사유','전체 ms','Ego→첫 drain ms','준비 후 ms','지면 진입 나이 ms','400ms 잔여 ms','지면 ms','준비→core ms','만료 진단 정리'),[(r['repeat'],r['mode'],r['tick'],r['reason'],r['scheduled_to_feedback_ms'],(r['readiness_partition'] or {}).get('ego_to_first_drain_ms'),(r['readiness_partition'] or {}).get('ready_to_ground_ms'),r['audit'].get('ground_entry_age_ms'),r['audit'].get('remaining_400ms_at_ground_ms'),(r['readiness_partition'] or {}).get('ground_provider_ms'),(r['readiness_partition'] or {}).get('prepare_to_core_ms'),r['deadline_payload_cleared']) for r in rejected])
    page+='<p>잔여 기한은 저장된 최초 Ego 수신부터 지면 진입까지를 400ms에서 뺀 보조 값입니다. 새 기한을 부여하지 않습니다. 기한 뒤 만료 스냅샷의 fresh=false만으로 계산 진입 시 입력이 없었다고 해석하지 않습니다.</p><h2>지연 상위 프레임</h2>'
    page+=table(('회차','QoS','tick','전체 ms','일치','정확 clock 관측','clock 앞섬 ms','준비 후 clock 적용 ms','적용→도달 관측 ms','선행 구간 중첩 ms','지면 wall−CPU ms'),[(r['repeat'],r['mode'],r['tick'],r['scheduled_to_feedback_ms'],r['matched'],r['exact_clock_seen'],*[r['audit'].get(k) for k in ('clock_ahead_ms','clock_apply_after_ready_ms','clock_observation_after_apply_ms','predecessor_overlap_ms','ground_wall_minus_thread_cpu_ms')]) for r in sorted(focus,key=lambda r:r['scheduled_to_feedback_ms'],reverse=True)[:20]])
    page+='<p>정확 clock 관측은 해당 결과 생성까지의 callback 기록이며 wire 손실 수가 아닙니다. clock·CPU 보조 값은 기존 구간에 중첩돼 합산하지 않습니다. 프레임 전체 wait 횟수는 지속 시간이나 특정 구간의 원인이 아닙니다. 음수 wall−CPU 차이는 원값대로 보존합니다.</p><p>동일 기록 반복과 실행 시점 부하 차이가 남습니다. RELIABLE/네트워크/CPU를 직접 원인으로 확정하거나 정책을 자동 채택하지 않습니다. 지면/발 UNKNOWN·정상 객체 금지·시효·watchdog을 유지합니다. bag 읽기·검출 추론·판단·제어는 기존 측정 밖입니다.</p><p><a href="queue_context.json">모든 초과·거부와 전후 맥락</a> · <a href="frames.csv">원본 전체 CSV</a></p>'
    (out/'index.html').write_text(page,encoding='utf-8');(out/'queue_context.json').write_text(json.dumps(details,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    fields=('repeat','mode','tick','stamp_ns','matched','reason','scheduled_to_feedback_ms','exact_clock_seen')+READINESS_PARTS+('predecessor_overlap_ms','after_predecessor_ms','ground_entry_age_ms','remaining_400ms_at_ground_ms','clock_ahead_ms','clock_apply_after_ready_ms','clock_observation_after_apply_ms','ground_wall_minus_thread_cpu_ms','final_drain_wall_minus_thread_cpu_ms')
    with (out/'frames.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields);w.writeheader()
        for r in rows:w.writerow({k:r.get(k,(r['readiness_partition'] or {}).get(k,r['audit'].get(k))) for k in fields})
    return dict(status='complete',**report,source_output_status=meta['output_status'],source_stream_status=meta['stream_status'],replay_performed=False,operational_default_changed=False,whole_pipeline_20hz_validated=False)


def run(args,out):
    m,watched=load(args.baseline.expanduser().resolve());report,rows=analyze(m);result=emit_report(m,report,rows,out)
    require(all(sha(p)==h for p,h in watched.items()),'CLOCK_QOS_AUDIT_INPUT_CHANGED');result['input_sha256']=watched
    print('CLOCK_QOS_AUDIT='+json.dumps(report['modes'])+'\nREPORT_HTML='+str(out/'index.html'),flush=True);return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--baseline',type=Path,required=True);p.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day45');args=p.parse_args();root=args.output_root.expanduser();root.mkdir(parents=True,exist_ok=True);out=Path(tempfile.mkdtemp(prefix='clock_qos_audit_',dir=root))
    try:m=run(args,out);code,marker=0,'FUSION_CLOCK_QOS_AUDIT_COMPLETE'
    except Exception as e:m=dict(status='error',error=str(e));print('ERROR: '+str(e),flush=True);code,marker=1,'FUSION_CLOCK_QOS_AUDIT_FAIL'
    m['runner_sha256']=sha(__file__);(out/'summary.json').write_text(json.dumps(m,ensure_ascii=False,indent=2,allow_nan=False)+'\n');print('RESULT_DIR='+str(out)+'\n'+marker,flush=True);return code


if __name__=='__main__':raise SystemExit(main())
