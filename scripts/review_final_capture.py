#!/usr/bin/env python3
"""One entry point for recorded S1/S2/S3/S5/S6/S7/F1 evidence."""
import argparse
import json
from pathlib import Path
from final_scenario_review import review_capture

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--capture',type=Path,required=True)
    p.add_argument('--evaluation',type=Path)
    p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():raise ValueError('OUTPUT_EXISTS')
    result=review_capture(a.capture,a.evaluation)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
    print('SCENARIO_REVIEW',result['scenario_id'],a.output)
    return 0

if __name__=='__main__':
    raise SystemExit(main())
