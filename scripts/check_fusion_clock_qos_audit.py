#!/usr/bin/env python3
"""D45 regressions using uploaded D44 traces and the locked native reference."""
import argparse
from copy import deepcopy
import csv
import json
from pathlib import Path
import sys
import tempfile
import audit_fusion_clock_qos as D


def check(args):
    out=Path(tempfile.mkdtemp(prefix='clock_qos_audit_tests_',dir='/tmp'));source=D.read(args.uploaded);cases=[]
    before=D.sha(args.uploaded)
    def passed(name):cases.append(dict(name=name,status='passed'));print('CLOCK_QOS_AUDIT_CASE='+name+':passed',flush=True)
    report,rows=D.analyze(source)
    assert report['modes']['best_effort']['matched']==882 and report['modes']['best_effort']['late_frames']==103
    assert report['modes']['reliable']['matched']==880 and report['modes']['reliable']['late_frames']==237 and report['modes']['reliable']['rejection_reasons']=={'COMPUTE_DEADLINE':2};passed('uploaded_all_runs_rejections_and_totals_retained')
    assert report['modes']['reliable']['first_drain_at_least_10ms']==report['modes']['reliable']['predecessor_overlap_at_least_95pct']==217;passed('predecessor_overlap_observed_in_real_traces')
    badrows=[r for r in rows if not r['matched']];assert [round(r['audit']['remaining_400ms_at_ground_ms'],6) for r in badrows]==[.79342,25.09854];passed('original_400ms_remaining_budget_and_negative_differences')
    page=out/'uploaded_report';page.mkdir();D.emit_report(source,report,rows,page);details=D.read(page/'queue_context.json')
    assert len(details)==340 and sum(not r['matched'] for r in details)==2
    assert all(all((n['repeat'],n['mode'])==(r['repeat'],r['mode']) for n in r['neighbors']) for r in details)
    assert len(list(csv.DictReader((page/'frames.csv').open())))==1764;passed('all_late_and_rejected_context_and_all_frame_csv')
    assert all(r['audit']['predecessor_overlap_ms'] is None for r in rows if r['tick']==19993);passed('predecessor_does_not_cross_run_boundaries')
    m=deepcopy(source);r=m['runs'][0]['cases']['recording_20hz']['rows'][0];r['cpu']['ground_thread_cpu_ms']=r['partition']['ground_provider_ms']+.01
    _,a=D.analyze(m);assert a[0]['audit']['ground_wall_minus_thread_cpu_ms']<0;passed('signed_wall_minus_cpu_preserved')
    def first(m):return m['runs'][0]['cases']['recording_20hz']['rows'][0]
    def expired(m):return next(r for v in m['runs'] for r in v['cases']['recording_20hz']['rows'] if not r['matched'])
    def bad(name,modify,error):
        m=deepcopy(source);modify(m)
        try:D.analyze(m)
        except ValueError as e:assert error in str(e),(name,str(e))
        else:raise AssertionError(name)
        passed(name)
    bad('nonfinite_time_rejected',lambda m:first(m).update(sender_to_feedback_ms=float('nan')),'FRAME_TIME_INVALID')
    bad('coverage_change_rejected',lambda m:m['runs'][0]['cases']['recording_20hz']['coverage'].update(D32_outputs_matched=0),'D44_COVERAGE_CHANGED')
    bad('case_p95_change_rejected',lambda m:m['runs'][0]['cases']['recording_20hz']['timings']['scheduled_to_feedback_ms'].update(p95_ms=0),'D44_TIMING_CHANGED')
    bad('phase_p95_change_rejected',lambda m:m['phase_timings']['best_effort']['ground_provider_ms'].update(p95_ms=0),'D44_PHASE_TIMING_CHANGED')
    bad('reordered_rows_rejected',lambda m:m['runs'][0]['cases']['recording_20hz']['rows'].reverse(),'FRAME_ORDER_CHANGED')
    bad('omission_success_rejected',lambda m:m['runs'][0]['cases']['synthetic_missing_points']['rows'][4].update(matched=True),'RESULT_CLASS_CHANGED')
    bad('qos_extra_factor_rejected',lambda m:m['runs'][0]['cases']['recording_20hz']['clock_selected_qos'].update(depth=2),'QOS_FACTOR_CHANGED')
    bad('exact_clock_flag_change_rejected',lambda m:first(m).update(exact_clock_seen=not first(m)['exact_clock_seen']),'CLOCK_DELIVERY_CHANGED')
    bad('clock_correlation_change_rejected',lambda m:first(m)['clock_delivery']['observed'].update(applied_ns=10**18),'CLOCK_CORRELATION_CHANGED')
    bad('deadline_flag_change_rejected',lambda m:expired(m).update(deadline_payload_cleared=False),'DEADLINE_FLAG_CHANGED')
    bad('rejected_frame_counted_as_matched_rejected',lambda m:expired(m).update(matched=True),'RESULT_CLASS_CHANGED')
    bad('expired_preparation_retained_rejected',lambda m:expired(m).update(point_prepare_ms=1.),'EXPIRED_SUMMARY_PAYLOAD_REMAINS')
    bad('false_preserved_status_rejected',lambda m:m['output_status'].update(reliable='RECORDED_OUTPUTS_PRESERVED'),'D44_TOP_STATUS_CHANGED')
    bad('readiness_sum_change_rejected',lambda m:first(m)['readiness_partition'].update(ready_to_ground_ms=999),'READINESS_ACCOUNTING_CHANGED')
    bad('timestamp_order_change_rejected',lambda m:first(m)['readiness_trace'].update(first_drain_ns=1),'READINESS_ORDER_CHANGED')
    bad('wait_counter_change_rejected',lambda m:first(m)['readiness_trace'].update(wait_observations={'CLOCK_NOT_READY':0}),'WAIT_COUNTER_INVALID')
    bad('protected_cache_eviction_rejected',lambda m:first(m)['cache_retention'].update(queued_evictions=1),'CACHE_PROTECTION_CHANGED')
    bad('feedback_suppression_rejected',lambda m:first(m)['input_feedback_counts'].update(suppressed=1),'FEEDBACK_COUNTS_CHANGED')
    bad('negative_cpu_time_rejected',lambda m:first(m)['cpu'].update(ground_thread_cpu_ms=-1),'CPU_OBSERVATION_INVALID')
    # Change feedback arrival only, keeping the existing receiver/clock trace.
    def retime(m,target):
        case=m['runs'][0]['cases']['recording_20hz'];r=case['rows'][0];delta=target-r['scheduled_to_feedback_ms']
        r['scheduled_to_feedback_ms']=target;r['sender_to_feedback_ms']+=delta;r['partition']['outside_receiver_ms']+=delta;r['readiness_partition']['receiver_end_to_feedback_ms']+=delta
        r['readiness_largest']=max(r['readiness_partition'],key=r['readiness_partition'].get);r['largest_measured_interval']=max(r['partition'],key=r['partition'].get)
        case['timings']={k:D.stats([v[k] for v in case['rows']]) for k in D.TIMES}
        for k in D.READINESS_PARTS:m['phase_timings']['best_effort'][k]=D.stats([r['readiness_partition'][k] for v in m['runs'] if v['mode']=='best_effort' for r in v['cases']['recording_20hz']['rows'] if r['readiness_complete']])
    m=deepcopy(source);retime(m,50.);a,_=D.analyze(m);assert a['modes']['best_effort']['late_frames']==103
    m=deepcopy(source);retime(m,50.000001);a,_=D.analyze(m);assert a['modes']['best_effort']['late_frames']==104;passed('50ms_boundary_is_strict')
    native,watched=D.load(args.baseline);a,rr=D.analyze(native);assert a['modes']['best_effort']['rejected']==5 and a['modes']['best_effort']['late_profiled_frames']==0
    empty=out/'native_report';empty.mkdir();D.emit_report(native,a,rr,empty);assert all(r['audit']=={} for r in D.read(empty/'queue_context.json') if not r['readiness_complete']);passed('locked_native_incomplete_expired_traces_accepted')
    altered=out/'altered';altered.mkdir()
    for name,modify,error in (
        ('changed_D44_runner_rejected',lambda m:m.update(runner_sha256='0'*64),'D44_BASELINE_CHANGED'),
        ('changed_D44_input_rejected',lambda m:m['input_sha256'].update({next(iter(m['input_sha256'])):'0'*64}),'D44_INPUT_CHANGED')):
        m=deepcopy(native);modify(m);(altered/'summary.json').write_text(json.dumps(m))
        try:D.load(altered)
        except ValueError as e:assert error in str(e)
        else:raise AssertionError(name)
        passed(name)
    assert before==D.sha(args.uploaded) and all(D.sha(p)==h for p,h in watched.items()) and 'rclpy' not in sys.modules;passed('read_only_inputs_and_standard_library_only')
    value=dict(status='passed',case_count=len(cases),cases=cases,uploaded_D44_summary_processed=True,actual_user_MCAP_replayed=False,new_ROS_replay_performed=False,input_files_unchanged=True)
    (out/'summary.json').write_text(json.dumps(value,indent=2)+'\n');print('RESULT_DIR='+str(out)+'\nFUSION_CLOCK_QOS_AUDIT_TESTS_PASS')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--uploaded',type=Path,required=True);p.add_argument('--baseline',type=Path,required=True);check(p.parse_args())
