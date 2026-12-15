#!/usr/bin/env python3
"""Prepare/run/review one immutable final experiment batch. Preparation never starts CARLA."""
import argparse
from copy import deepcopy
from itertools import product
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import yaml
from final_validation_core import sha
import run_final_carla_validation as capture
from final_experiment_policy import DECISIONS,stopping_screen

ROOT=capture.ROOT
METHODS=('proposed','aeb','fixed_slow')


def source_hashes():
    return {str(p.relative_to(ROOT)):sha(p) for base in ('src','scripts')
            for p in sorted((ROOT/base).rglob('*')) if p.is_file()
            and p.suffix in ('.py','.yaml','.json','.xml','.c','.h')
            and not any(x in p.parts for x in ('__pycache__','egg-info'))}


def scenes(suite):
    names=['s1','s2_45','s2_8','s2_14','s3_latest','s7','f1','s5_night','s5_rain','s5_night_rain',
           's6_van','s6_bus','s2_r1','s2_r2']
    result=[]
    for name in names:
        scene=yaml.safe_load((ROOT/'scenarios'/capture.CASES[name]).read_text())
        result.append((name,scene))
        if name in ('s2_r1','s2_r2'):
            empty=deepcopy(scene);empty['id']='S3';empty['pedestrian']['enabled']=False
            empty['variant']=scene['road_env']+'_occlusion_only'
            result.append(('s3_'+scene['road_env'].lower(),empty))
    if suite=='creep':
        base=next(scene for name,scene in result if name=='s2_8')
        trials=[]
        for distance,cap in product((2.,3.,4.5),(1.,1.5,2.,3.)):
            scene=deepcopy(base);scene['variant']=f'creep_d{distance}_v{cap}_offset0p5'
            scene['pedestrian']['trigger_distance']=distance;scene['route']['ego_offset']=.5
            scene['experiment']={'creep_speed_mps':cap,'offset_left_m':.5,'kind':'creep_selection'}
            trials.append((scene['variant'].replace('.','p'),scene))
        for cap in (1.,1.5,2.,3.):
            scene=deepcopy(base);scene['id']='S3';scene['pedestrian']['enabled']=False
            scene['variant']=f'creep_empty_v{cap}_offset0p5';scene['route']['ego_offset']=.5
            scene['experiment']={'creep_speed_mps':cap,'offset_left_m':.5,'kind':'creep_empty'}
            trials.append((scene['variant'].replace('.','p'),scene))
        scene=deepcopy(base);scene['id']='S3';scene.pop('occluder');scene['pedestrian']['enabled']=False
        scene['variant']='unoccluded_reference';scene['route']['ego_offset']=.5
        scene['experiment']={'creep_speed_mps':1.,'offset_left_m':.5,'kind':'unoccluded_reference'}
        trials.append(('s3_unoccluded_reference',scene))
        return trials
    if suite!='grid':return result
    base=next(scene for name,scene in result if name=='s2_8')
    grid=[]
    for distance,speed,limit in product((4.5,8.,14.),(1.,2.,3.),(4.17,6.,8.33)):
        scene=deepcopy(base);scene['variant']=f'grid_d{distance}_vp{speed}_cap{limit}'
        scene['pedestrian'].update(trigger_distance=distance,speed=speed)
        scene['initial_ego_speed_mps']=limit
        for zone in scene['zones']:zone['speed_limit']=8.33
        grid.append((scene['variant'].replace('.','p'),scene))
    for limit in (4.17,6.,8.33):
        scene=deepcopy(base);scene['id']='S3';scene['pedestrian']['enabled']=False
        scene['variant']=f'grid_no_ped_cap{limit}'
        scene['initial_ego_speed_mps']=limit
        for zone in scene['zones']:zone['speed_limit']=8.33
        grid.append((scene['variant'].replace('.','p'),scene))
    return grid


def prepare(output,suite,seeds,repetitions,*,cross_distance=None,crossing_end_spacing=0.):
    output=Path(output).resolve()
    if output.exists():raise ValueError('BATCH_OUTPUT_EXISTS')
    if not seeds or len(set(seeds))!=len(seeds) or any(type(seed) is not int or seed<0 for seed in seeds):
        raise ValueError('INVALID_SEEDS')
    if not 1<=repetitions<=10:raise ValueError('INVALID_REPETITIONS')
    if suite not in ('smoke','comparison','grid','creep'):raise ValueError('INVALID_SUITE')
    if cross_distance is not None and (not math.isfinite(cross_distance) or cross_distance <= 0):
        raise ValueError('INVALID_CROSS_DISTANCE')
    if (not math.isfinite(crossing_end_spacing) or crossing_end_spacing<0
            or crossing_end_spacing and cross_distance is None):
        raise ValueError('INVALID_CROSSING_END_SPACING')
    entries=[];materialized={}
    for label,original in scenes(suite):
        for seed in seeds:
            scene=deepcopy(original);scene['seed']=seed
            if cross_distance is not None:
                pedestrians = scene.get('pedestrians', [scene.get('pedestrian', {})])
                for index,person in enumerate(pedestrians):
                    if 'cross_distance' in person:
                        person['cross_distance'] = cross_distance+crossing_end_spacing*(len(pedestrians)-1-index)
            scene.setdefault('max_ticks',1200)
            scene.setdefault('weather',dict(label='clear',preset='ClearNoon',sun_altitude_angle=45.,
                cloudiness=20.,precipitation=0.,precipitation_deposits=0.,wetness=0.,fog_density=2.,
                street_lights='auto',ego_headlights='auto'))
            relative=f'scenarios/{label}_seed{seed}.yaml'
            materialized[relative]=yaml.safe_dump(scene,sort_keys=False,allow_unicode=True)
            for repeat in range(1,repetitions+1):
                for method in (('proposed',) if suite=='smoke' else METHODS):
                    name=f'{label}_seed{seed}_rep{repeat}_{method}'
                    entries.append(dict(name=name,label=label,seed=seed,repeat=repeat,method=method,
                        scenario=relative,requires_render_quality='Epic' if scene['id']=='S5' else None,
                        road_env=scene.get('road_env'),scenario_id=scene['id'],
                        physical_condition_status='unverified_until_CARLA_capture',
                        requested_approach_limit_mps=scene['zones'][0]['speed_limit'],
                        actual_trigger_speed_mps=None,preclassified_unavoidable=None,excluded_from_collision_goal=False,
                        entry_speed_definition=DECISIONS['entry_speed']['definition'],
                        initial_ego_speed_mps=scene.get('initial_ego_speed_mps'),
                        creep_speed_mps=scene.get('experiment',{}).get('creep_speed_mps',1.),
                        preclassified_stopping_model=stopping_screen(scene.get('initial_ego_speed_mps',0.),scene.get('pedestrian',{}).get('trigger_distance',0.)) if suite=='grid' and scene['id']=='S2' else None))
    output.mkdir(parents=True)
    (output/'scenarios').mkdir()
    for name,content in materialized.items():(output/name).write_text(content)
    for entry in entries:entry['scenario_sha256']=sha(output/entry['scenario'])
    result=dict(schema='troy.final.batch.v1',suite=suite,seeds=seeds,repetitions=repetitions,
        source_sha256=source_hashes(),entries=entries,cross_distance_override_m=cross_distance,
        crossing_end_spacing_m=crossing_end_spacing,
        execution='prepared_only_no_CARLA',scenario_passed=None,decisions=DECISIONS,
        notes=['S6 inner lane defaults: left=0/right=1; R1/R2 width=4.0.',
               'Final S7 is explicitly final_restart_0p2; original 1m/s YAML remains a separate regression condition.',
               'Approach limit is a requested zone cap, not a guaranteed actual entry speed; log actual trigger speed.',
               'Grid fixes initial entry speed and applies predeclared stopping-distance screening. It never equates inadequate stopping distance with unavoidable collision.',
               'S5 requires operator-confirmed Epic server rendering; CARLA weather does not automatically change tire friction.'])
    (output/'batch.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    return result


def load_batch(batch):
    batch=Path(batch).resolve()
    manifest=json.loads((batch/'batch.json').read_text())
    if manifest.get('schema')!='troy.final.batch.v1':raise ValueError('UNSUPPORTED_BATCH')
    for entry in manifest['entries']:
        path=(batch/entry['scenario']).resolve()
        if not path.is_relative_to(batch/'scenarios') or sha(path)!=entry['scenario_sha256']:
            raise ValueError('BATCH_SCENARIO_CHANGED')
    return batch,manifest


def execute(batch,carla_root,*,resume=False,rate=.1,only=None,half='false'):
    batch,manifest=load_batch(batch)
    if not math.isfinite(rate) or not 0<rate<=1:raise ValueError('INVALID_REALTIME_RATE')
    if half not in ('true','false'):raise ValueError('INVALID_HALF')
    if manifest['source_sha256']!=source_hashes():raise ValueError('BATCH_SOURCE_CHANGED_REPREPARE')
    selected=[e for e in manifest['entries'] if only is None or e['label']==only]
    if not selected:raise ValueError('NO_SELECTED_BATCH_ENTRIES')
    outcomes=[]
    for entry in selected:
        if manifest['source_sha256']!=source_hashes():raise ValueError('SOURCE_CHANGED_DURING_BATCH')
        configuration=batch/'execution_configuration.json'
        settings=dict(realtime_rate=rate,half=half,
                      timing_enabled=bool(os.environ.get('TROY_PIPELINE_TIMING_DIR')))
        if configuration.exists() and json.loads(configuration.read_text())!=settings:
            raise ValueError('BATCH_RATE_CHANGED_USE_NEW_BATCH')
        if not configuration.exists():configuration.write_text(json.dumps(settings,indent=2)+'\n')
        destination=batch/'captures'/entry['name']
        if destination.exists():
            previous=json.loads((destination/'capture.json').read_text())
            if not resume:raise ValueError('CAPTURE_EXISTS_USE_NEW_BATCH_OR_RESUME')
            if (previous.get('status')!='captured_requires_scenario_review'
                or previous.get('scenario_sha256')!=entry['scenario_sha256']
                or previous.get('method')!=entry['method']
                or previous.get('source_sha256')!=manifest['source_sha256']
                or previous.get('parameters_verified') is not True):
                raise ValueError('EXISTING_CAPTURE_INCOMPLETE_OR_DIFFERENT:'+entry['name'])
            receipt=destination/'bridge_evaluation.jsonl'
            if not previous.get('bag_sha256') or not receipt.exists() or sha(receipt)!=previous.get('bridge_receipt_sha256'):
                raise ValueError('RESUME_RECEIPTS_MISSING_OR_CHANGED')
            if sha(destination/'scenario.yaml')!=entry['scenario_sha256']:raise ValueError('RESUME_SCENARIO_CHANGED')
            for name,digest in previous.get('bag_sha256',{}).items():
                if sha(destination/'bag'/name)!=digest:raise ValueError('RESUME_BAG_CHANGED')
            outcomes.append(dict(name=entry['name'],status='already_captured_pending_review'))
            continue
        command=[sys.executable,'-B',str(ROOT/'scripts/run_final_carla_validation.py'),'--case','custom',
            '--scenario',str(batch/entry['scenario']),'--profile','latest','--method',entry['method'],
            '--carla-root',str(Path(carla_root).expanduser().resolve()),'--output',str(destination),
            '--realtime-rate',str(rate),'--half',half,'--creep-speed',str(entry.get('creep_speed_mps',1.)),'--video']
        process=subprocess.run(command,cwd=ROOT)
        outcomes.append(dict(name=entry['name'],returncode=process.returncode))
        (batch/'execution.json').write_text(json.dumps(dict(outcomes=outcomes,scenario_passed=None),indent=2)+'\n')
        if process.returncode:raise RuntimeError('BATCH_STOPPED_CAPTURE_ERROR:'+entry['name'])
    return outcomes


def review_batch(batch,output):
    from final_scenario_review import review_capture
    from compare_final_captures import compare_captures
    batch,manifest=load_batch(batch);output=Path(output)
    if output.exists():raise ValueError('REVIEW_OUTPUT_EXISTS')
    reports=[];groups={}
    for entry in manifest['entries']:
        folder=batch/'captures'/entry['name']
        if not (folder/'capture.json').exists():
            reports.append(dict(name=entry['name'],status='not_run'));continue
        try:
            receipt=json.loads((folder/'capture.json').read_text())
            if receipt.get('scenario_sha256')!=entry['scenario_sha256'] or receipt.get('method')!=entry['method'] or receipt.get('source_sha256')!=manifest['source_sha256']:
                raise ValueError('CAPTURE_DOES_NOT_MATCH_BATCH')
            result=review_capture(folder)
            reports.append(dict(name=entry['name'],status='recorded_requires_review',report=result))
            groups.setdefault((entry['scenario_sha256'],entry['repeat']),{})[entry['method']]=folder
        except Exception as error:reports.append(dict(name=entry['name'],status='invalid',error=str(error)))
    comparisons=[]
    for (condition,repeat),methods in groups.items():
        if 'proposed' in methods and 'aeb' in methods:
            comparisons.append(dict(condition_sha256=condition,repeat=repeat,
                report=compare_captures(methods['proposed'],methods['aeb'],methods.get('fixed_slow'))))
    output.mkdir(parents=True)
    result=dict(schema='troy.final.batch.review.v1',batch_root=str(batch),runs=reports,comparisons=comparisons,
                complete_record_count=sum(r['status']=='recorded_requires_review' for r in reports),
                expected_count=len(manifest['entries']),scenario_passed=None)
    (output/'review.json').write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    import csv
    with (output/'results.csv').open('w',newline='') as stream:
        fields=['name','status','route_finished','collision_observed','minimum_stop_front_clearance_m','bridge_cycle_p95_ms']
        writer=csv.DictWriter(stream,fieldnames=fields);writer.writeheader()
        for r in reports:writer.writerow({k:r.get('report',{}).get(k) if k not in ('name','status') else r[k] for k in fields})
    return result


def main():
    p=argparse.ArgumentParser(description=__doc__);sub=p.add_subparsers(dest='action',required=True)
    prep=sub.add_parser('prepare');prep.add_argument('--output',type=Path,required=True)
    prep.add_argument('--suite',choices=['smoke','comparison','grid','creep'],default='smoke')
    prep.add_argument('--seeds',type=int,nargs='+',default=[1]);prep.add_argument('--repetitions',type=int,default=1)
    prep.add_argument('--cross-distance',type=float,help='Override crossing travel in batch copies only; measured road clearance still required')
    prep.add_argument('--crossing-end-spacing',type=float,default=0.,help='Earlier walkers travel farther in batch copies to avoid blocking the same endpoint')
    run=sub.add_parser('run');run.add_argument('--batch',type=Path,required=True);run.add_argument('--carla-root',type=Path,required=True)
    run.add_argument('--resume',action='store_true');run.add_argument('--only');run.add_argument('--realtime-rate',type=float,default=.1)
    run.add_argument('--half',choices=['false','true'],default='false')
    review=sub.add_parser('review');review.add_argument('--batch',type=Path,required=True);review.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    try:
        if a.action=='prepare':
            r=prepare(a.output,a.suite,a.seeds,a.repetitions,cross_distance=a.cross_distance,crossing_end_spacing=a.crossing_end_spacing);print('BATCH_PREPARED',len(r['entries']))
        elif a.action=='run':execute(a.batch,a.carla_root,resume=a.resume,rate=a.realtime_rate,only=a.only,half=a.half)
        else:
            r=review_batch(a.batch,a.output);print('BATCH_REVIEW',r['complete_record_count'],r['expected_count'])
        return 0
    except Exception as error:
        print(type(error).__name__+': '+str(error),file=sys.stderr);return 2

if __name__=='__main__':raise SystemExit(main())
