"""A missing authenticated STOP must never re-enable the live bridge."""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

from live_control import LiveControl

S = 1_000_000_000


class ParkedStopRetry(unittest.TestCase):
    def setUp(self):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = Path(folder.name)
        self.node = Mock()
        self.node.create_publisher.return_value.get_subscription_count.return_value = 1
        self.control = LiveControl(self.node, self.folder, Mock(), recover_io=True)
        self.control.state = 'failed'
        self.control.owner = b'controller'
        self.now = 100*S
        for clock in ('time_ns', 'monotonic_ns'):
            mock = patch('live_control.time.'+clock, side_effect=lambda: self.now)
            mock.start()
            self.addCleanup(mock.stop)

    def advance(self, seconds, *, fresh=True):
        self.now += round(seconds*S)
        if fresh:
            self.control.odom_ns = self.control.scan_ns = self.now

    def settle_and_request(self):
        self.control.recover()
        self.advance(.7)
        self.control.recover()
        self.assertEqual(self.control.state, 'recovering')
        self.assertFalse(self.control.ready())

    def reply(self, state, *, accepted=False):
        ticket = self.control.ticket
        (self.folder/f'response-{ticket}.json').write_text(json.dumps({
            'id':ticket, 'state':state, 'accepted':accepted, 'ack_ns':self.now}))
        self.control.tick()

    def assert_only_stop_requests(self, count):
        requests = sorted(self.folder.glob('request-*.json'))
        self.assertEqual(len(requests), count)
        self.assertTrue(all(json.loads(path.read_text())['action']=='recover_stop' for path in requests))
        self.control.pub.publish.assert_not_called()

    def test_waits_for_link_backoff_and_new_feedback_after_authentication(self):
        self.advance(0)
        self.settle_and_request()
        self.reply('STOP_UNCONFIRMED')
        self.assertFalse(self.control.ready())
        self.advance(3)
        self.control.recover()
        self.assert_only_stop_requests(1)
        self.advance(2, fresh=False)
        self.control.recover()
        self.assert_only_stop_requests(1)
        self.advance(0)
        self.settle_and_request()
        self.reply('DISARMED', accepted=True)
        self.assertFalse(self.control.ready())
        self.control.tick()  # Samples have the same stamp as the reply.
        self.assertIsNone(self.control.recovery_healthy_since)
        self.advance(.1)
        self.control.tick()
        self.advance(.7)
        self.control.tick()
        self.assertTrue(self.control.ready())
        self.assert_only_stop_requests(2)

    def test_missing_replies_leave_the_bridge_locked_after_three_attempts(self):
        for backoff in (0, 4, 7):
            self.advance(backoff)
            self.settle_and_request()
            self.reply('STOP_UNCONFIRMED')
        self.advance(7)
        self.control.recover()
        self.assertFalse(self.control.ready())
        self.assertIn('stop_unconfirmed_restart_required', self.control.readiness_report()['blocked_by'])
        self.assert_only_stop_requests(3)

    def test_retry_window_expires_without_fresh_feedback(self):
        self.advance(0)
        self.settle_and_request()
        self.reply('STOP_UNCONFIRMED')
        self.advance(31)
        self.control.recover()
        self.assertFalse(self.control.ready())
        self.assert_only_stop_requests(1)


if __name__ == '__main__':
    unittest.main()
