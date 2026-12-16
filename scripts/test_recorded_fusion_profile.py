"""Check retry accounting, nested clocks and comparison failures without ROS."""
import csv
from pathlib import Path
import tempfile
import unittest
from profile_recorded_fusion import Recorder, check_source_changes, compare_csv, statistics


class RecordedProfileTests(unittest.TestCase):
    def recorder(self):
        self.now = 0
        rec = Recorder(lambda: self.now, lambda: self.now*2)
        rec.active_key = (1, 10, 500)
        return rec

    def advance(self, amount):
        self.now += amount
        return amount

    def test_nested_times_remain_inclusive_and_retries_accumulate(self):
        rec = self.recorder()
        def drain():
            self.advance(10)
            self.assertEqual(rec.call('decode', self.advance, 20), 20)
            self.advance(30)
        rec.call('drain', drain)
        rec.call('drain', self.advance, 5)
        stages = rec.frame()['stages']
        self.assertEqual(stages['drain'], dict(calls=2, wall_ns=65, thread_cpu_ns=130))
        self.assertEqual(stages['decode']['wall_ns'], 20)
        rec.active_key = (2, 10, 500)
        rec.call('drain', self.advance, 7)
        self.assertEqual(len(rec.frames), 2)
        self.assertEqual(rec.frame()['stages']['drain']['wall_ns'], 7)

    def test_exceptions_record_time_without_changing_error(self):
        rec = self.recorder()
        error = ValueError('original error')
        def fail():
            self.advance(9)
            raise error
        with self.assertRaises(ValueError) as seen:
            rec.call('decode', fail)
        self.assertIs(seen.exception, error)
        self.assertEqual(rec.frame()['stages']['decode']['wall_ns'], 9)
        rec.active_key = None
        self.assertEqual(rec.call('drain', self.advance, 4), 4)
        self.assertEqual(len(rec.frames), 1)

    def test_source_comparison_requires_exact_explicit_changes(self):
        old = {'core.py': 'old', 'node.py': 'same'}
        current = dict(old, **{'core.py': 'new'})
        with self.assertRaisesRegex(ValueError, 'SOURCE_MISMATCH'):
            check_source_changes(old, current)
        self.assertEqual(set(check_source_changes(old, current, ['core.py'])), {'core.py'})
        for declared in (['node.py'], ['core.py','node.py'], ['missing.py']):
            with self.assertRaisesRegex(ValueError, 'SOURCE_MISMATCH'):
                check_source_changes(old, current, declared)
        with self.assertRaisesRegex(ValueError, 'FILE_SET_MISMATCH'):
            check_source_changes(old, {'core.py': 'new'}, ['core.py'])
        self.assertEqual(check_source_changes(old, old), {})

    def test_p95_boundary_and_empty_group(self):
        result = statistics([50_000_000]*19+[60_000_000])
        self.assertEqual(result['p95_ms'], 50)
        self.assertEqual(result['over_50ms'], 1)
        self.assertIsNone(statistics([])['p95_ms'])

    def test_time_only_changes_allowed_but_output_changes_and_duplicate_ticks_fail(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            def write(name, rows):
                path = root/name
                with path.open('w', newline='') as stream:
                    writer = csv.DictWriter(stream, fieldnames=['tick','stamp_ns','response_wait_ms','aeb_response_count'])
                    writer.writeheader(); writer.writerows(rows)
                return path
            row = dict(tick='10', stamp_ns='500', response_wait_ms='1', aeb_response_count='1')
            old = write('old.csv', [row])
            new = write('new.csv', [dict(row, response_wait_ms='5')])
            self.assertTrue(compare_csv(new, old)['equal'])
            new = write('new.csv', [dict(row, aeb_response_count='0')])
            self.assertFalse(compare_csv(new, old)['equal'])
            new = write('new.csv', [row,row])
            with self.assertRaisesRegex(ValueError, 'DUPLICATE_CSV_TICK_STAMP'):
                compare_csv(new, old)


if __name__ == '__main__':
    unittest.main()
