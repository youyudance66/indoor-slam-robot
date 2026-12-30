"""Replay #10's collision/clearance sequence against the recovery state machine."""
from pathlib import Path
from types import SimpleNamespace
import tempfile
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import Pose, PoseStamped
from nav_msgs.msg import Path as RosPath
from rclpy.time import Time

from click_goal import sweep_block_at
from obstacle_recovery import Recovery, SPEED
from test_clearance import aisle, pose


class ParkedRetryTest(unittest.TestCase):
    def setUp(self):
        scratch = tempfile.TemporaryDirectory()
        self.addCleanup(scratch.cleanup)
        self.ns = 10_000_000_000
        self.clock = 5.
        for name, value in [('time_ns', lambda: self.ns), ('monotonic', lambda: self.clock)]:
            clock_patch = patch('obstacle_recovery.time.'+name, value)
            clock_patch.start()
            self.addCleanup(clock_patch.stop)
        self.live = SimpleNamespace(state='idle', healthy=Mock(return_value=True),
            ticket_dir=Path(scratch.name), last_stop_ack_ns=self.ns-1, scan_ns=self.ns,
            odom_ns=self.ns, last_odom_pose=Pose(), begin=Mock(), manual_command=Mock())
        self.grid = aisle(1.)
        self.node = SimpleNamespace(active=False, live=self.live, emit=Mock(), manual_map_issue=Mock(return_value=None),
            goal_observation=Mock(return_value=('clear', self.ns)), pose=pose(),
            manual_costmap=self.grid, readiness_checks=lambda: {'ready':True}, submit=Mock(return_value=True))
        self.recovery = Recovery(self.node, sweep_block_at, lambda _: 0., Mock())
        self.recovery.rear_issue = Mock(return_value=None)
        self.recovery.probe = SimpleNamespace(abandon=Mock(), busy=False, poll=Mock(return_value=None),
            start=Mock(), sent_ns=self.ns)
        self.route = [(0., 0.), (.12, 0.), (.20, 0.)]
        self.target = PoseStamped(), False
        self.update_map(False)
        self.recovery.attempt = 1  # Already tried the first parked replan.
        self.recovery.path = self.route
        self.update_map(True)
        self.assertTrue(self.recovery.accept_abort(self.target, False, False))
        self.assertEqual(self.recovery.phase, 'park_retreat')

    def update_map(self, occupied=False, unknown=False):
        self.ns += 50_000_000
        self.clock += .05
        self.grid.header.stamp = Time(nanoseconds=self.ns).to_msg()
        self.live.scan_ns = self.live.odom_ns = self.ns
        index = int(.31/.02)*self.grid.metadata.size_x+int((.115+.32)/.02)
        self.grid.data[index] = 254 if occupied else 255 if unknown else 0

    def start_probe(self):
        self.live.last_stop_ack_ns = self.ns
        self.recovery.tick()
        self.recovery.probe.start.assert_not_called()  # Need post-STOP data.
        self.update_map()
        self.recovery.tick()
        self.recovery.probe.start.assert_called_once()
        self.recovery.probe.sent_ns = self.ns
        plan = RosPath()
        plan.header.frame_id = 'map'
        for x, y in self.route:
            point = PoseStamped()
            point.pose.position.x, point.pose.position.y = x, y
            plan.poses.append(point)
        self.recovery.probe.poll.side_effect = [plan] + [None]*40

    def verify_route(self):
        self.start_probe()
        self.update_map()
        self.recovery.tick()
        self.recovery.tick()  # Repeat tick on the first grid; still parked.
        self.node.submit.assert_not_called()
        self.live.begin.assert_not_called()
        self.update_map()
        self.recovery.tick()
        self.node.submit.assert_called_once_with(self.target[0], auto_reverse=False, continuation=True)
        self.live.manual_command.assert_not_called()

    def next_abort(self, occupied=True):
        self.update_map(occupied=occupied)
        self.recovery.path = self.route
        self.assertTrue(self.recovery.accept_abort(self.target, True, False))
        self.live.last_stop_ack_ns = self.ns
        self.update_map(occupied=occupied)

    def test_returning_obstacle_can_trigger_retreat(self):
        self.verify_route()
        self.next_abort()
        self.recovery.tick()
        self.live.begin.assert_called_once_with(reverse=True, manual=True)
        self.assertAlmostEqual(self.live.manual_command.call_args.args[0].linear.x, -SPEED)
        self.assertEqual(self.recovery.retreats, 1)

    def test_returning_obstacle_still_requires_clear_rear(self):
        self.verify_route()
        self.next_abort()
        self.recovery.rear_issue.return_value = ('rear_coverage', {})
        self.recovery.tick()
        self.assertEqual(self.recovery.phase, 'rear_wait')
        self.live.begin.assert_not_called()
        self.live.manual_command.assert_not_called()

    def test_cannot_rearm_if_forward_entry_stays_unknown(self):
        self.start_probe()
        for _ in range(26):
            self.update_map(unknown=True)
            self.recovery.tick()
        self.node.emit.assert_any_call('avoid_stopped', reason='forward_route_unconfirmed')
        self.node.submit.assert_not_called()
        self.live.begin.assert_not_called()

    def test_does_not_repeat_cleared_obstacle_retry(self):
        self.verify_route()
        self.next_abort()
        self.update_map()  # Fresh post-STOP grid no longer corroborates the abort.
        self.recovery.tick()
        self.node.emit.assert_any_call('avoid_stopped', reason='clear_route_retry_used')
        self.assertEqual(self.node.submit.call_count, 1)
        self.live.begin.assert_not_called()

    def test_does_not_restart_after_loss_or_unconfirmed_stop(self):
        self.start_probe()
        self.update_map()
        self.recovery.tick()
        self.update_map()
        self.live.healthy.return_value = False
        self.recovery.tick()
        self.node.emit.assert_any_call('avoid_stopped', reason='feedback_not_ready')
        self.live.healthy.return_value = True
        self.update_map(occupied=True)
        self.live.state = 'stopping'
        self.assertTrue(self.recovery.accept_abort(self.target, True, False))
        self.live.state = 'idle'  # No new authenticated STOP timestamp.
        self.recovery.tick()
        self.node.emit.assert_any_call('avoid_stopped', reason='stop_or_feedback_unconfirmed')
        self.node.submit.assert_not_called()
        self.live.begin.assert_not_called()


if __name__ == '__main__':
    unittest.main()
