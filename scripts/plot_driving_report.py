#!/usr/bin/env python3
"""Export charts from a verified saved report, without ROS or vehicle execution."""
import argparse
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/pp_eval'))
from pp_eval.driving_plots import write_plots


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--report-dir', type=Path, required=True)
    parser.add_argument('--output-root', type=Path, default=Path.home()/'pp_notes/day9')
    args = parser.parse_args()
    try:
        out, summary = write_plots(args.report_dir.expanduser(), args.output_root.expanduser())
    except (OSError, ValueError, TypeError, KeyError, OverflowError, RecursionError) as error:
        print('ERROR: '+str(error), file=sys.stderr, flush=True)
        print('DRIVING_PLOT_ERROR', flush=True)
        return 2
    print('DATA_ORIGIN='+summary['origin'], flush=True)
    print('CLOSED_LOOP_PROVENANCE=NOT_VERIFIED', flush=True)
    print('PLOT_DIR='+str(out), flush=True)
    print('PNG_FILE='+str(out/'comparison.png'), flush=True)
    print('DRIVING_PLOT_COMPLETE', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
