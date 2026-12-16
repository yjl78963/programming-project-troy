#!/usr/bin/env python3
"""Finalize completed replay receipts without replaying decisions or accepting scenarios."""
import argparse
import json
from pathlib import Path
from collections import Counter
from summarize_continuation_replays import summarize
from run_uncertainty_originals import compare
from replay_uncertain_policy import write


def rows(path):return [json.loads(line) for line in (path/'ticks.jsonl').open()]


def compact_comparison(left,right):
    result=compare(left,right)
    keys=('tick','stamp_ns','ego_s','ego_speed','risk_count','risk_speed','risk_emergency','risk_reason','target_count','target_speed','target_emergency','mode')
    for field,item in result['first_examples'].items():
        for side in ('left','right'):
            original=item[side];item[side]={k:original.get(k) for k in keys}
            item[side]['fusion_reason']=original['fusion'].get('reason')
    result['all_prefix_request_counts']={}
    for name,path in [('modified',left),('comparison',right)]:
        data=rows(path)
        result['all_prefix_request_counts'][name]=dict(ticks=len(data),positive_risk_requests=sum(x['risk_speed'] is not None and x['risk_speed']>0 for x in data),
            zero_risk_requests=sum(x['risk_speed']==0 for x in data),emergency_risk_requests=sum(bool(x['risk_emergency']) for x in data))
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();r=a.root
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    a.output.mkdir(parents=True)
    sources={
        's2_norule':r/'holdfix_s2_01/s2_norule/modified',
        's2_rule':r/'holdfix_A_01/s2_rule/modified',
        'lap290_a':r/'holdfix_A_01/lap290_a/modified',
        'lap290_b':r/'holdfix_B_01/lap290_b/modified',
        's6_rule':r/'holdfix_A_01/s6_rule/modified',
        'lap_kids':r/'holdfix_B_01/lap_kids/modified',
        'rules13_s6':r/'holdfix_rules13_01/s6_rule/modified',
        'lap_props':r/'holdfix_props_01/lap_props/modified'}
    receipt=dict(schema='troy.continuation-final.v1',cases={k:summarize(v) for k,v in sources.items()},
        scenario_passed=None,mandatory_original_condition_gate=False,CARLA_runs=0)
    write(a.output/'holdfix_all_receipts.json',receipt)
    comparisons={}
    for name,path in [('rules13_s6',r/'holdfix_rules13_01/s6_rule'),('lap_props',r/'holdfix_props_01/lap_props')]:
        comparisons[name]=compact_comparison(path/'modified',path/'comparison')
    write(a.output/'holdfix_source_comparisons.json',comparisons)
    before=r/'remaining_final_01/lap_kids/modified';after=sources['lap_kids']
    old_plan=json.load(open(before/'input_plan.json'));new_plan=json.load(open(after/'input_plan.json'))
    assert old_plan['bag_sha256']==new_plan['bag_sha256'] and old_plan['capture_sha256']==new_plan['capture_sha256']
    assert old_plan['runtime_profile']['nodes']==new_plan['runtime_profile']['nodes']
    new_rows={x['tick']:x for x in rows(after)};recovered=[]
    for old in rows(before):
        if not old['evaluation_selected'] or (old['risk_count']==1 and old['target_count']==1):continue
        new=new_rows[old['tick']]
        assert old['stamp_ns']==new['stamp_ns'] and new['risk_count']==new['target_count']==1
        assert new['risk_speed']==new['target_speed']==0.
        recovered.append(dict(tick=old['tick'],stamp_ns=old['stamp_ns'],before_risk_count=old['risk_count'],
            after_risk_count=new['risk_count'],after_risk_reason=new['risk_reason'],after_risk_speed=new['risk_speed'],
            after_target_speed=new['target_speed'],after_supervisor=new['mode']))
    assert len(recovered)==8
    write(a.output/'holdfix_eight_response_ticks.json',dict(same_bag=True,same_node_profile=True,
        before_missing=8,after_missing=receipt['cases']['lap_kids']['summary']['missing_or_duplicate_response_ticks'],ticks=recovered,
        movement_authorized_by_fix=False))
    timing={}
    for variant in ['off','on']:
        path=r/('holdfix_timing_'+variant+'_replay');summary=json.load(open(path/'summary.json'))
        plan=json.load(open(path/'input_plan.json'));spans=json.load(open(r/('holdfix_timing_'+variant+'_spans/summary.json')))
        # Also verify the exact final module bytes for both instrumented runs.
        verified=summarize(path)
        timing[variant]=dict(latency_ms=summary['latency_ms'],missing_rate=summary['missing_rate'],
            safe_move_request_count=len(summary['safe_move_request_ticks']),node_profile=plan['runtime_profile']['nodes'],
            bag_sha256=plan['bag_sha256'],stages=spans,
            verified_source_sha256=verified['verified_final_source_sha256'])
    assert timing['off']['bag_sha256']==timing['on']['bag_sha256']
    for node,values in timing['off']['node_profile'].items():
        other=timing['on']['node_profile'][node]
        assert {k:v for k,v in values.items() if k!='lidar_continuation_enabled'}=={k:v for k,v in other.items() if k!='lidar_continuation_enabled'}
    timing['interpretation']=dict(same_input_and_instrumentation=True,sequential_after_other_replays=True,
        p95_target_50ms_met=False,C3_and_original_DDS_included=False,nested_spans_additive=False,
        scope='ego publication to same-tick Risk/target; local wall and per-stage thread CPU')
    write(a.output/'holdfix_timing_comparison.json',timing)
    copied=[]
    for path in [r/'local_s2_norule',*(r/'expanded_02'/n/'original_copy' for n in ['s2_rule','lap290_a','lap290_b','s6_rule']),
                 r/'remaining_final_01/lap_kids/original_copy',r/'rules13_s6_final_01/s6_rule/original_copy',r/'holdfix_props_01/lap_props/original_copy']:
        d=json.load(open(path/'copy_provenance.json'));assert d['complete']
        copied.append(d)
    write(a.output/'holdfix_original_copy_provenance.json',dict(copies=copied,original_file_writes_by_task=False,
        initial_mount='ro during initial probes and checked snapshot',resume_mount_at_2336='rw; not changed by this task',
        original_inputs_opened_read_only=True,permanent_hardware_repair_proven=False))
    runtime_sources={'s2_norule':r/'holdfix_s2_01/s2_norule/runtime.json',
        **{n:r/'holdfix_A_01'/n/'runtime.json' for n in ['s2_rule','lap290_a','s6_rule']},
        **{n:r/'holdfix_B_01'/n/'runtime.json' for n in ['lap_kids','lap290_b']},
        'rules13_s6':r/'holdfix_rules13_01/s6_rule/runtime.json','lap_props':r/'holdfix_props_01/lap_props/runtime.json'}
    for name,path in runtime_sources.items():write(a.output/('holdfix_runtime_'+name+'.json'),json.load(open(path)))
    report=[]
    for name,x in receipt['cases'].items():
        s=x['summary'];report.append(dict(case=name,input_ticks=s['ticks'],evaluation_ticks=s['evaluation_ticks'],
            move_requests=x['safe_move_request_count'],missing=s['missing_or_duplicate_response_ticks'],
            last_1s=s['final_1s_all_move_requests_safe'],longest_zero_s=s['longest_continuous_zero_risk_request_s'],latency_ms=s['latency_ms']))
    write(a.output/'holdfix_summary_table.json',report)
    print(json.dumps(dict(final_source_cases=len(sources),response_ticks_recovered=len(recovered),
        source_comparison_differences={k:v['differences'] for k,v in comparisons.items()},
        CARLA_runs=0,scenario_passed=None),ensure_ascii=False))


if __name__=='__main__':main()
