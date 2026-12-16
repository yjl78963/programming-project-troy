#!/usr/bin/env python3
"""Evaluate recorded detections with explicit GT visibility confirmation; no inference."""
import argparse
import csv
import json
from pathlib import Path
import sys
import tempfile
import traceback

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/pp_eval'))
from pp_eval.detection_bag import evaluate_bag


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag',type=Path,required=True)
    parser.add_argument('--visibility-confirmed',action='store_true',
                        help='Use only when GT visibility generation is externally confirmed')
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day8')
    args=parser.parse_args()
    args.output_root.mkdir(parents=True,exist_ok=True)
    out=Path(tempfile.mkdtemp(prefix='detection_evaluation_',dir=args.output_root))
    report=dict(status='read_error',real_model_performance_evaluated=False)
    try:
        report=evaluate_bag(args.bag,visibility_confirmed=args.visibility_confirmed)
        sidecar=args.bag.expanduser().resolve()/'evaluation_fixture.json'
        if sidecar.is_file() and json.loads(sidecar.read_text()).get('origin')=='synthetic_handcount':
            report['origin']='synthetic_declared_by_sidecar'
        with (out/'frames.csv').open('w',newline='') as stream:
            writer=csv.DictWriter(stream,fieldnames=('tick','stamp_ns','status','tp','fp','fn'),extrasaction='ignore')
            writer.writeheader();writer.writerows(report['frames'])
        print('DATA_ORIGIN='+report['origin'],flush=True)
        print('COUNTS='+json.dumps(report['counts_on_complete_frames']),flush=True)
        print('METRICS='+json.dumps(report['metrics']),flush=True)
        for reason in report['blocking_reasons']:
            print('CHECK: '+reason,flush=True)
    except Exception:
        report.update(status='read_error',metrics=None,per_object=None,traceback=traceback.format_exc())
        print(report['traceback'],flush=True)
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    marker={'complete':'DETECTION_BAG_EVALUATION_COMPLETE','incomplete':'DETECTION_BAG_EVALUATION_INCOMPLETE'}
    print('RESULT_DIR='+str(out),flush=True)
    print(marker.get(report['status'],'DETECTION_BAG_EVALUATION_ERROR'),flush=True)
    return 0 if report['status']=='complete' else 1


if __name__=='__main__':
    raise SystemExit(main())
