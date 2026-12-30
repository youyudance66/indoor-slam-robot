"""Replay short Nav2 feedback jitter and verify the bridge's hard boundaries."""
import tempfile
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import Twist
from live_control import LiveControl

MS = 1_000_000
NOW = 10_000*MS


class NavFeedbackTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        node = Mock()
        node.create_publisher.return_value.get_subscription_count.return_value = 1
        self.fault = Mock()
        self.bridge = LiveControl(node, directory.name, self.fault)
        self.bridge.owner = self.bridge.bound_owner = b'controller'
        self.bridge.state = 'driving'
        self.bridge.was_forwarded = True
        self.bridge.emit = Mock()
        self.clock = patch('live_control.time.time_ns', return_value=NOW)
        self.clock.start()
        self.addCleanup(self.clock.stop)

    def step(self, *, odom=280, scan=390, command=40):
        b = self.bridge
        b.odom_ns, b.scan_ns, b.cmd_ns = [NOW-age*MS for age in (odom,scan,command)]
        b.tick()

    def test_active_nav_accepts_jitter_then_recovers_on_a_new_sample(self):
        self.step()
        self.assertEqual(self.bridge.state, 'driving')
        self.assertEqual(self.bridge.readiness_report()['blocked_by'], [])
        self.assertEqual(self.bridge.readiness_report()['feedback_limits_ms'], {'odom':300, 'scan':400})
        self.step(odom=35, scan=130)
        self.fault.assert_not_called()
        self.bridge.latest = Twist()
        self.bridge.latest.linear.x = .09
        self.bridge.forward()
        self.bridge.emit.assert_called_once_with(self.bridge.latest,self.bridge.cmd_ns)

    def test_continued_silence_or_expired_command_stops(self):
        for odom,scan,command,reason,retryable in [(301,130,40,'odom_stale',True),
                (35,401,40,'lidar_stale',True), (280,390,121,'cmd_stale',False)]:
            with self.subTest(reason=reason):
                self.bridge.state = 'driving'
                self.step(odom=odom, scan=scan, command=command)
                self.assertEqual(self.bridge.state, 'stopping')
                self.assertEqual(self.fault.call_args.kwargs['blocked_by'], [reason])
                self.assertEqual(self.fault.call_args.kwargs['retryable'], retryable)
                stop = self.bridge.emit.call_args.args[0]
                self.assertEqual((stop.linear.x,stop.angular.z), (0.,0.))

    def test_initial_motion_and_manual_or_retreat_still_use_old_limits(self):
        for state, forwarded, manual in [('arming',False,False), ('driving',False,False), ('driving',True,True)]:
            with self.subTest(state=state, forwarded=forwarded, manual=manual):
                b = self.bridge
                b.state, b.was_forwarded, b.manual = state, forwarded, manual
                # Check before tick as a controller callback can arrive first.
                b.odom_ns, b.scan_ns, b.cmd_ns = NOW-280*MS, NOW-390*MS, NOW-40*MS
                b.latest = Twist()
                b.latest.linear.x = .06
                b.emit.reset_mock()
                b.forward()
                b.emit.assert_not_called()
                self.step()
                self.assertEqual(b.state,'stopping')
                self.assertEqual(self.fault.call_args.kwargs['blocked_by'], ['odom_stale','lidar_stale'])


if __name__ == '__main__':
    unittest.main()
