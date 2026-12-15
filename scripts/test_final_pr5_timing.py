import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from analyze_pipeline_timing import analyze
from pp_tracking.pipeline_timing import measure


class TimingTests(unittest.TestCase):
    def capture(self, folder):
        folder = Path(folder)
        (folder/'capture.json').write_text(json.dumps(dict(run_id='run', pipeline_timing=dict(enabled=False))))
        row = dict(run_id='run', kind='frame', tick=1, stamp_ns=2, start_ns=0, end_ns=100_000_000,
            perception_judgment_start_ns=10_000_000, perception_judgment_end_ns=90_000_000,
            stage_times=dict(sensor_wait_start_ns=0, sensor_wait_end_ns=10_000_000,
                             publish_start_ns=10_000_000, publish_end_ns=40_000_000))
        (folder/'bridge_evaluation.jsonl').write_text(json.dumps(row)+'\n')
        return folder

    def test_serial_parts_do_not_expand_original_pj_interval(self):
        with tempfile.TemporaryDirectory() as folder:
            result = analyze(self.capture(folder))
        self.assertEqual(result['perception_judgment_ms']['p95'], 80.)
        self.assertEqual(result['bridge_stages_ms']['publish_conversion_visibility']['p95'], 30.)
        self.assertEqual(result['bridge_stages_ms']['after_publish_to_command']['p95'], 50.)
        self.assertFalse(result['node_span_instrumentation']['enabled'])
        self.assertEqual(result['node_span_count'], 0)

    def test_stage_start_cannot_redefine_pj_interval(self):
        with tempfile.TemporaryDirectory() as folder:
            capture = self.capture(folder)
            p = capture/'bridge_evaluation.jsonl'
            row = json.loads(p.read_text())
            row['stage_times']['publish_start_ns'] += 1
            p.write_text(json.dumps(row)+'\n')
            with self.assertRaisesRegex(ValueError, 'INVALID_BRIDGE_STAGE_TIMES'):
                analyze(capture)

    def test_span_match_requires_tick_and_stamp(self):
        with tempfile.TemporaryDirectory() as folder:
            capture = self.capture(folder)
            (capture/'pipeline_timing').mkdir()
            span = dict(run_id='run',stage='risk.compute',tick=1,stamp_ns=999,
                        start_ns=0,end_ns=1,elapsed_ms=.000001,thread_cpu_ms=0.)
            (capture/'pipeline_timing/spans-1.jsonl').write_text(json.dumps(span)+'\n')
            result=analyze(capture)
            self.assertEqual(result['longest_bridge_samples'][0]['stage_spans'], [])

    def test_idle_callbacks_keep_result_without_emitting_span(self):
        class Probe:
            last_key=done=(1,2)
            pending=None
            @measure('risk.callback')
            def action(self):return 7
        with tempfile.TemporaryDirectory() as folder:
            with patch.dict('os.environ', {'TROY_PIPELINE_TIMING_DIR':folder}):
                self.assertEqual(Probe().action(), 7)
            self.assertEqual(list(Path(folder).glob('*.jsonl')), [])


if __name__ == '__main__':unittest.main()
