#!/usr/bin/env python3
"""Calculate declared JSON run records. No ROS, simulation or algorithm execution."""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/pp_eval'))
from pp_eval.driving_json import write_report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/day9')
    args = parser.parse_args()
    try:
        out, report = write_report(args.input.expanduser(), args.output_root.expanduser())
    except (OSError, ValueError, TypeError, OverflowError, RecursionError) as error:
        print('ERROR: '+str(error), file=sys.stderr, flush=True)
        print('DRIVING_JSON_EVALUATION_ERROR', flush=True)
        return 2
    print('DATA_ORIGIN='+report['comparison']['origin'], flush=True)
    print('INPUT_SHA256='+report['input_sha256'], flush=True)
    print('CLOSED_LOOP_PROVENANCE=NOT_VERIFIED', flush=True)
    print('EVALUATION_DIR='+str(out), flush=True)
    print('DRIVING_JSON_EVALUATION_COMPLETE', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
