"""Offline diagnostics: malformed packets and reconnects cannot invent a stop."""
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from drive_stop_report import DriveStopRecorder, decode, read_stops
from link_report import report


class StopReportTests(unittest.TestCase):
    def test_decode_boards_and_rejected_input(self):
        self.assertIsNone(decode(''))
        self.assertIsNone(decode('1,88440,450,8,5,12,26,31,0'))
        self.assertIsNone(decode('1,88440,450,8,5,12,26,31,10'))
        parsed = decode('17,88440,450,8,5,12,26,31,5')
        self.assertEqual(parsed['reason'], 'BAD_INPUT')
        self.assertEqual(parsed['rejected_input'], 'FUTURE_STAMP')
        self.assertEqual(parsed['last_stm32_ack_age_ms'], 31)
        parsed = decode('18,88460,450,1,2,-1,-1,-1,0')
        self.assertIsNone(parsed['last_accepted_age_ms'])

    def test_retained_stop_is_matched_to_time_not_current_goal(self):
        start = 1_797_166_967_184_000_000
        stop = start + 5_880_000_000
        stamp = stop + 6_500_000_000  # first received after reconnect
        with TemporaryDirectory() as tmp:
            folder = Path(tmp)
            capture = DriveStopRecorder(folder)
            (folder/'events.jsonl').write_text('\n'.join((
                f'{{"event":"submitted","goal":3,"at_ns":{start}}}',
                f'{{"event":"finished","goal":3,"at_ns":{start+11_000_000_000}}}',
                f'{{"event":"submitted","goal":4,"at_ns":{start+11_500_000_000}}}')))
            values = dict(drive_stop_v1='17,88440,6500,9,5,304,303,300,0')
            capture.record(values, 0, stamp, 4, 'idle')
            self.assertFalse(capture.path.exists())
            values['epoch_synced'] = '1'
            capture.record(values, stamp, stamp+50_000_000, 4, 'idle')
            values['drive_stop_v1'] = '17,88440,7500,9,5,304,303,300,0'
            capture.record(values, stamp+1_000_000_000, stamp+1_050_000_000, 4, 'idle')
            self.assertEqual(len(read_stops(folder)), 1)
            stops = report(folder)['vehicle_control_stops']
        self.assertEqual(stops[0]['goal_at_receipt'], 4)
        self.assertEqual(stops[0]['navigation_goal'], 3)
        self.assertEqual(stops[0]['estimated_stop_ns'], stop)
        self.assertEqual(stops[0]['reason'], 'INPUT_EXPIRED')


if __name__ == '__main__':
    unittest.main()