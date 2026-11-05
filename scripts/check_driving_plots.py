#!/usr/bin/env python3
"""Plot checks plus plotting the user's latest D9-4 report. No algorithm run."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/pp_eval'))
from pp_eval import driving_json as io
from pp_eval import driving_plots as plots
from check_driving_json import document


class PlotTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix='driving_plot_test_')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)

    def report(self, data=None):
        path = self.root/'input.json'
        path.write_text(json.dumps(document() if data is None else data))
        return io.write_report(path, self.root/'reports')[0]

    def change(self, folder, function):
        path = folder/'summary.json'
        report = json.loads(path.read_text())
        function(report)
        path.write_text(json.dumps(report))

    def test_png_svg_manifest_and_immutable_input(self):
        folder = self.report()
        original = (folder/'summary.json').read_bytes()
        out, result = plots.write_plots(folder, self.root/'plots')
        self.assertEqual((out/'comparison.png').read_bytes()[:8],b'\x89PNG\r\n\x1a\n')
        svg = (out/'comparison.svg').read_text()
        self.assertIn('SYNTHETIC EXAMPLE - NOT ALGORITHM PERFORMANCE',svg)
        self.assertEqual(result['values']['traversal_time_s'],[2.4,2.0,3.0])
        self.assertEqual(result['unknown'],[])
        self.assertFalse(result['closed_loop_provenance_verified'])
        self.assertEqual((folder/'summary.json').read_bytes(),original)
        self.assertEqual(result['source_report_sha256'],hashlib.sha256(original).hexdigest())

    def test_unknown_is_not_a_zero_bar(self):
        fig, ax = plots.plt.subplots()
        try:
            plots.panel(ax,[None,0.0,-.2],'clearance','m')
            self.assertEqual(len(ax.patches),2)
            self.assertIn('UNKNOWN',[text.get_text() for text in ax.texts])
            self.assertIn('0',[text.get_text() for text in ax.texts])
            self.assertLess(ax.get_ylim()[0],-.2)
        finally:
            plots.plt.close(fig)

    def test_unknown_values_survive_file_export(self):
        data = document(); run = data['runs'][1]
        run.update(completed=False,collisions=None,collision_log_complete=False)
        run['samples'][3].update(front_clearance_m=None,processing_ns=None)
        out, result = plots.write_plots(self.report(data),self.root/'plots')
        self.assertIsNone(result['values']['collision_event_count'][1])
        self.assertTrue(all(v is None for v in result['values']['traversal_increase_vs_aeb_pct']))
        self.assertIn('UNKNOWN',(out/'comparison.svg').read_text())

    def test_changed_input_snapshot_rejected(self):
        folder = self.report()
        path = folder/'input_snapshot.json'
        path.write_bytes(path.read_bytes()+b'\n')
        with self.assertRaisesRegex(ValueError,'INPUT_SNAPSHOT_HASH_MISMATCH'):
            plots.checked_report(folder)

    def test_changed_metric_or_null_rejected(self):
        for value in (99.0,None,False):
            folder = self.report()
            self.change(folder,lambda r:r['comparison']['rows'][0]['metrics'].update(traversal_time_s=value))
            with self.subTest(value=value),self.assertRaisesRegex(ValueError,'REPORT_METRICS_MISMATCH'):
                plots.checked_report(folder)
        folder = self.report()
        self.change(folder,lambda r:r['comparison']['rows'][0]['metrics'].update(collision_event_count=False))
        with self.assertRaisesRegex(ValueError,'REPORT_METRICS_MISMATCH'):
            plots.checked_report(folder)

    def test_source_version_mismatch_rejected(self):
        folder = self.report()
        self.change(folder,lambda r:r.update(source_sha256={}))
        with self.assertRaisesRegex(ValueError,'REPORT_SOURCE_VERSION_MISMATCH'):
            plots.checked_report(folder)

    def test_bad_report_version_status_and_units(self):
        for key,value in [('schema_version',True),('status','failed'),('input_units',{})]:
            folder = self.report()
            self.change(folder,lambda r:r.update({key:value}))
            with self.subTest(key=key),self.assertRaises(ValueError): plots.checked_report(folder)

    def test_duplicate_report_keys_and_missing_snapshot(self):
        folder = self.report()
        (folder/'summary.json').write_text('{"x":1,"x":2}')
        with self.assertRaisesRegex(ValueError,'DUPLICATE_JSON_KEY'): plots.checked_report(folder)
        folder = self.report(); (folder/'input_snapshot.json').unlink()
        with self.assertRaises(FileNotFoundError): plots.checked_report(folder)

    def test_latest_report_selection_and_missing_report(self):
        with self.assertRaisesRegex(ValueError,'NO_DRIVING_JSON_REPORT'): plots.latest_report(self.root)
        older = self.root/'driving_json_old/evaluations/driving_report_old'
        older.mkdir(parents=True)
        source = self.report()
        for name in ('summary.json','input_snapshot.json'):
            (older/name).write_bytes((source/name).read_bytes())
        plots.checked_report(older)
        os.utime(older/'summary.json',ns=(1_000_000_000,1_000_000_000))
        folder = self.root/'driving_json_one/evaluations/driving_report_one'
        folder.mkdir(parents=True)
        (folder/'summary.json').write_text('latest is invalid')
        os.utime(folder/'summary.json',ns=(2_000_000_000,2_000_000_000))
        self.assertEqual(plots.latest_report(self.root),folder)
        with self.assertRaises(ValueError): plots.checked_report(plots.latest_report(self.root))

    def test_cli_outputs_new_folder_and_rejects_modified_report(self):
        folder = self.report()
        command = [sys.executable,str(ROOT/'scripts/plot_driving_report.py'),
                   '--report-dir',str(folder),'--output-root',str(self.root/'plots')]
        for _ in range(2):
            result = subprocess.run(command,text=True,capture_output=True)
            self.assertEqual(result.returncode,0,result.stdout+result.stderr)
            self.assertIn('DRIVING_PLOT_COMPLETE',result.stdout)
        self.assertEqual(len(list((self.root/'plots').glob('driving_plot_*'))),2)
        self.change(folder,lambda r:r.update(input_sha256='modified'))
        result = subprocess.run(command,text=True,capture_output=True)
        self.assertEqual(result.returncode,2)
        self.assertIn('DRIVING_PLOT_ERROR',result.stdout)
        self.assertEqual(len(list((self.root/'plots').glob('driving_plot_*'))),2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output-root',type=Path,default=Path.home()/'pp_notes/day9')
    parser.add_argument('--report-dir',type=Path)
    args = parser.parse_args(); args.output_root.mkdir(parents=True,exist_ok=True)
    out = Path(tempfile.mkdtemp(prefix='driving_plot_check_',dir=args.output_root))
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(PlotTests))
    report = dict(status='failed',tests_run=result.testsRun,failures=len(result.failures),errors=len(result.errors),
                  scope='plot export and integrity checks; no algorithm or vehicle execution')
    if result.wasSuccessful():
        try:
            source = args.report_dir or plots.latest_report(args.output_root)
            command = [sys.executable,str(ROOT/'scripts/plot_driving_report.py'),
                       '--report-dir',str(source),'--output-root',str(out/'plots')]
            completed = subprocess.run(command,text=True,capture_output=True)
            print(completed.stdout,end='',flush=True)
            if completed.stderr: print(completed.stderr,file=sys.stderr,end='',flush=True)
            report.update(status='passed' if completed.returncode==0 else 'failed',
                          source_report=str(source),cli_exit_code=completed.returncode)
        except (OSError, ValueError) as error:
            report['error'] = str(error)
            print('ERROR: '+str(error),flush=True)
    (out/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print('RESULT_DIR='+str(out),flush=True)
    print('DRIVING_PLOTS_CHECK_PASS' if report['status']=='passed' else 'DRIVING_PLOTS_CHECK_FAIL',flush=True)
    return 0 if report['status']=='passed' else 1


if __name__ == '__main__':
    raise SystemExit(main())
