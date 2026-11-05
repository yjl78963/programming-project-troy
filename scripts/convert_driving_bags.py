#!/usr/bin/env python3
"""Convert three declared method bags into the existing JSON evaluation pipeline."""
import argparse
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/pp_eval'))
from pp_eval.driving_bag import convert


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--manifest',type=Path,required=True)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day10')
    parser.add_argument('--plots',action='store_true')
    args=parser.parse_args()
    try:
        out,result=convert(args.manifest,args.output_root)
        print('DATA_ORIGIN_DECLARED='+result['origin_declared'],flush=True)
        print('CLOSED_LOOP_PROVENANCE=NOT_VERIFIED',flush=True)
        print('UNPROVIDED_METRICS=front_clearance_m,processing_ns',flush=True)
        print('OUTPUT_JSON='+result['comparison_input'],flush=True)
        print('EVALUATION_DIR='+result['evaluation_dir'],flush=True)
        if args.plots:
            from pp_eval.driving_plots import write_plots
            plots,_=write_plots(result['evaluation_dir'],out/'plots')
            print('PLOT_DIR='+str(plots),flush=True)
        print('CONVERSION_DIR='+str(out),flush=True)
        print('DRIVING_BAG_CONVERSION_COMPLETE',flush=True)
        return 0
    except Exception as error:
        print('ERROR: '+str(error),file=sys.stderr,flush=True)
        print('DRIVING_BAG_CONVERSION_ERROR',flush=True)
        return 2


if __name__=='__main__':
    raise SystemExit(main())
