#!/usr/bin/env python3
"""Check mapped pins in fresh local Git repositories, without legacy objects or downloads."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
import collect_aeb_runtime_context as collector
import prepare_aeb14_workspace as aeb
import prepare_aeb_gpu_environment as gpu
import prepare_carla_server as carla
from replay_recorded_recovery import ROOT


def git(repo, *args):
    return subprocess.check_output(['git', '-C', str(repo), *args], stderr=subprocess.DEVNULL)


class PreparationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='troy_pin_smoke_')
        self.repo = Path(self.temporary.name)/'repo'
        subprocess.run(['git', 'init', '--quiet', str(self.repo)], check=True)
        git(self.repo, 'fetch', '--quiet', str(ROOT), aeb.TRIAL, aeb.CONTROL)
        git(self.repo, 'checkout', '--quiet', '--detach', aeb.TRIAL)

    def tearDown(self):
        self.temporary.cleanup()

    def materialize(self):
        return subprocess.run([sys.executable, str(ROOT/'scripts/materialize_replay_context.py'),
                               str(self.repo)], capture_output=True, text=True)

    def test_materialize_idempotent_and_preserve_conflict(self):
        first = self.materialize()
        self.assertEqual(first.returncode, 0, first.stderr)
        report = json.loads(first.stdout)
        self.assertEqual(report['control_pin'], aeb.CONTROL)
        self.assertTrue(report['created_files'])
        second = self.materialize()
        self.assertEqual(second.returncode, 0, second.stderr)
        self.assertEqual(json.loads(second.stdout)['created_files'], [])
        target = self.repo/report['created_files'][0]
        target.write_bytes(b'custom source retained')
        self.assertNotEqual(self.materialize().returncode, 0)
        self.assertEqual(target.read_bytes(), b'custom source retained')

    def test_aeb_provider_hashes_and_atomic_conflict(self):
        paths = git(self.repo, 'ls-tree', '-r', '--name-only', aeb.CONTROL,
                    '--', *aeb.ROOTS).decode().splitlines()
        target = self.repo/paths[-1]
        target.parent.mkdir(parents=True, exist_ok=True)
        original = target.read_bytes() if target.exists() else None
        target.write_bytes(b'custom provider retained')
        before = git(self.repo, 'status', '--porcelain=v1', '-z')
        with self.assertRaisesRegex(ValueError, 'PRESERVE_CUSTOM_CHANGE'):
            aeb.prepare(self.repo, Path(self.temporary.name)/'failed.json')
        self.assertEqual(git(self.repo, 'status', '--porcelain=v1', '-z'), before)
        self.assertEqual(target.read_bytes(), b'custom provider retained')
        if original is None:
            target.unlink()
        else:
            target.write_bytes(original)
        report = aeb.prepare(self.repo, Path(self.temporary.name)/'manifest.json')
        self.assertEqual(report['trial_commit'], aeb.TRIAL)
        self.assertTrue(report['control_sources_sha256'])
        for name, digest in report['control_sources_sha256'].items():
            self.assertEqual(hashlib.sha256((self.repo/name).read_bytes()).hexdigest(), digest)
            self.assertEqual((self.repo/name).read_bytes(), git(self.repo, 'show', aeb.CONTROL+':'+name))
        self.assertEqual(git(self.repo, 'rev-parse', 'HEAD').decode().strip(), aeb.TRIAL)

    def test_reference_bytes_and_integration_baseline(self):
        for revision, name, expected in (
                (gpu.COLLECTOR_REVISION, 'collect_aeb_runtime_context.py', gpu.COLLECTOR_SHA256),
                (carla.GPU_REVISION, 'prepare_aeb_gpu_environment.py', carla.GPU_SHA)):
            git(self.repo, 'fetch', '--quiet', str(ROOT), revision)
            raw = git(self.repo, 'show', revision+':scripts/'+name)
            self.assertEqual(hashlib.sha256(raw).hexdigest(), expected)
        baseline = json.loads((ROOT/'scripts/integration_p0_baseline.json').read_text())
        git(self.repo, 'fetch', '--quiet', str(ROOT), baseline['baseline_commit'])
        for name, expected in baseline['required_source_sha256'].items():
            raw = git(self.repo, 'show', baseline['baseline_commit']+':'+name)
            self.assertEqual(hashlib.sha256(raw).hexdigest(), expected, name)

    def test_saved_prior_evidence(self):
        path = Path.home()/'pp_notes/isolated_integration/isolated_3agosd6h/summary.json'
        if not path.is_file():
            self.skipTest('Saved laptop evidence is unavailable')
        prior, report, snapshot = collector.prior_results(path)
        self.assertEqual(report['cases'], 48)
        self.assertEqual(report['recorded_revision'], prior['revision'])
        self.assertEqual(report['mapped_revision'], collector.VERIFIED_RELEASE)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(PreparationTests))
    report = dict(status='passed' if result.wasSuccessful() else 'failed', cases=result.testsRun,
                  skipped=[reason for _, reason in result.skipped],
                  scope='Local Git/provider preparation and saved evidence; no GPU/CARLA install or original AEB replay')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2)+'\n')
    raise SystemExit(0 if result.wasSuccessful() else 1)
