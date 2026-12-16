#!/usr/bin/env python3
"""Yongjae's final collector (run_final_carla_validation.py) with demo.launch.py (Kim Jaewon 12/14).

Same arguments, outputs and checks as the collector; only the launch file is swapped for
pp_bringup/launch/demo.launch.py (presentation_trial + traffic-rule stops, scenarios 5 and 6)
and /planning/rule_status is added to the bag. The collector file itself is not modified.

    python3 scripts/run_rule_capture.py --case custom --scenario scenarios/s6_school_bus.yaml \
        --output ~/pp_final_runs/rules/s6 --carla-root ~/carla [--rule-stops false]
"""
import importlib.util
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent


def main():
    args = list(sys.argv[1:])
    rule = 'true'
    if '--rule-stops' in args:
        i = args.index('--rule-stops')
        rule = args[i+1]
        del args[i:i+2]
    if rule not in ('true', 'false'):
        raise SystemExit('--rule-stops must be true or false')
    spec = importlib.util.spec_from_file_location('final_collector', HERE/'run_final_carla_validation.py')
    collector = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(collector)
    original = collector.commands
    demo = str(HERE.parent/'src/pp_bringup/launch/demo.launch.py')

    def commands(a):
        scenario, latest, launch, record = original(a)
        launch = list(launch)
        trial = [i for i, x in enumerate(launch) if x.endswith('presentation_trial.launch.py')]
        if len(trial) != 1:
            raise RuntimeError('COLLECTOR_LAUNCH_CHANGED')
        launch[trial[0]] = demo
        launch.append('rule_stops:='+rule)
        for topic in ('/planning/rule_status','/perception/rule_detections'):
            if topic not in record:
                record = [*record, topic]
        return scenario, latest, launch, record
    collector.commands = commands
    sys.argv = [sys.argv[0], *args]
    return collector.main()


if __name__ == '__main__':
    raise SystemExit(main())
