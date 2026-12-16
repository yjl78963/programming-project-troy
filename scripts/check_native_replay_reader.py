#!/usr/bin/env python3
"""Check original CDR/time/type preservation through the native MCAP fallback."""
from pathlib import Path
import tempfile
import unittest

import rosbag2_py
from rclpy.serialization import serialize_message
from std_msgs.msg import String
from replay_recorded_recovery import native_mcap_records, records, source_files


class NativeReaderTest(unittest.TestCase):
    def test_filter_bytes_order_and_empty_selection(self):
        with tempfile.TemporaryDirectory() as temporary:
            bag = Path(temporary)/'bag'
            writer = rosbag2_py.SequentialWriter()
            writer.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'),
                        rosbag2_py.ConverterOptions('cdr', 'cdr'))
            for name in ('/selected', '/ignored'):
                writer.create_topic(rosbag2_py.TopicMetadata(
                    name=name, type='std_msgs/msg/String', serialization_format='cdr'))
            expected = []
            for index, name in enumerate(('/selected', '/ignored', '/selected')):
                raw = serialize_message(String(data='original-'+str(index)))
                stamp = 1000000000+index*50000000
                writer.write(name, raw, stamp)
                if name == '/selected':
                    expected.append((name, 'std_msgs/msg/String', bytes(raw), stamp))
            del writer
            files = source_files(bag)
            self.assertEqual(list(native_mcap_records(files[0], {'/selected'})), expected)
            self.assertEqual(list(records(files, {'/selected'})), expected)
            self.assertEqual(list(native_mcap_records(files[0], {'/absent'})), [])


if __name__ == '__main__':
    unittest.main()
