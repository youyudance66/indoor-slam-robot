"""Prove only nearby, already overlapping obstacles that we're leaving may be skipped."""
import math
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import Transform, Vector3
from sensor_msgs.msg import LaserScan

from click_goal import ClickGoal, manual_block_at, sweep_block_at, yaw
from obstacle_recovery import Recovery, SCAN_MAX_NS
from test_clearance import aisle


class ReverseDepartureTest(unittest.TestCase):
    def setUp(self):
        self.grid = aisle(1.)
        self.grid.metadata.origin.position.y = -.32
        # Reproduce #13: occupied 20 mm cell begins 61 mm in front of base_link.
        self.front = (19, 16)
        self.pose = Transform(translation=Vector3(x=-.001))
        self.pose.rotation.w = 1.0
        self.put(self.front, 254)

    def put(self, cell, cost):
        i, j = cell
        self.grid.data[j*self.grid.metadata.size_x+i] = cost

    def sweep(self, x_m=-.10, y_m=0., **args):
        p = self.pose.translation
        return sweep_block_at(self.grid, p.x, p.y, x_m, y_m, **args)

    def test_reverse_only_exits_shallow_existing_front_overlap(self):
        self.assertEqual(manual_block_at(self.grid,self.pose,-.06)['cell'], list(self.front))
        self.assertEqual(self.sweep()['cell'], list(self.front))
        self.assertIsNone(self.sweep(departing=True))
        for dx, dy in ((0., 0.), (.10, 0.), (0., -.10)):
            self.assertEqual(self.sweep(dx, dy, departing=True)['cell'], list(self.front))

    def test_exiting_does_not_skip_cells_rear_or_unknown(self):
        self.put((8,16), 254)
        self.assertEqual(self.sweep(departing=True)['cell'], [8,16])
        self.put((8,16), 255)
        self.assertEqual(self.sweep(departing=True)['cause'], 'unknown_cell')
        self.put((8,16), 0)
        self.put(self.front, 255)
        self.assertEqual(self.sweep(departing=True)['cause'], 'unknown_cell')

    def test_side_and_deep_overlaps_still_block(self):
        self.put((16,19), 254)  # Square touches the starting plane, no forward separation.
        self.assertEqual(self.sweep(departing=True)['cell'], [16,19])
        self.put((16,19), 0)
        self.put((18,16), 254)
        self.assertEqual(self.sweep(departing=True)['cell'], [18,16])

    def rear_fixture(self, now):
        scan = LaserScan(angle_min=-math.pi, angle_increment=math.pi/180.,
                         range_min=.10, range_max=5., ranges=[1.]*360)
        laser = Transform()
        laser.rotation.w = 1.
        live = SimpleNamespace(scan_ns=now-100_000_000, last_scan=scan,
                               inspect_owner=lambda:None, healthy=lambda now:True)
        node = SimpleNamespace(live=live, manual_costmap=self.grid, pose=self.pose,
            manual_map_issue=lambda now: None,
            tf=SimpleNamespace(lookup_transform=lambda *args:SimpleNamespace(transform=laser)))
        return node, live, scan

    def test_requires_fresh_rear_scan_even_when_map_allows_departure(self):
        now = 10_000_000_000
        node, live, scan = self.rear_fixture(now)
        recovery = Recovery(node, sweep_block_at, yaw, None)
        self.assertIsNone(recovery.rear_issue(.045, 0., now))
        scan.ranges[0] = .11
        self.assertEqual(recovery.rear_issue(.045, 0., now)[0], 'rear_obstacle')
        self.assertEqual(recovery.rear_issue(.045, 0., now)[1]['source'], 'scan')
        for i in range(12):
            scan.ranges[i] = float('inf')
        self.assertEqual(recovery.rear_issue(.045, 0., now)[0], 'rear_coverage')
        live.scan_ns = now-SCAN_MAX_NS-1
        self.assertEqual(recovery.rear_issue(.045, 0., now)[0], 'feedback_not_ready')


    def test_keyboard_escape_keeps_checking_rear_until_released(self):
        now = time.time_ns()
        node, live, scan = self.rear_fixture(now)
        live.begin, live.manual_command, live.end = Mock(), Mock(), Mock()
        with tempfile.TemporaryDirectory() as root:
            node.avoid = Recovery(node, sweep_block_at, yaw, None)
            node.web_dir, node.pose_stamp_ns = Path(root), now
            node.active = node.turn_trial = node.manual_escape = False
            node.serial = 1
            node.manual_press = node.manual_last = node.manual_lease = None
            node.avoiding, node.manual_ready = lambda:False, lambda:True
            node.clear_retry, node.emit = Mock(), Mock()
            node.stop_manual = ClickGoal.stop_manual.__get__(node)
            def press(key):
                return ((now, {'press':key*32, 'direction':'back', 'serial':1}), now, 'received')
            with patch('click_goal.read_manual_lease', side_effect=[press('a'), press('b'), press('b')]):
                for i in range(12):
                    scan.ranges[i] = float('inf')
                ClickGoal.manual_update(node)
                self.assertEqual(node.manual_detail['cause'], 'rear_coverage')
                live.begin.assert_not_called()
                scan.ranges = [1.]*360
                ClickGoal.manual_update(node)
                live.begin.assert_called_once_with(manual=True)
                self.assertLess(live.manual_command.call_args.args[0].linear.x, 0.)
                # The front grid no longer overlaps, but a newly visible rear
                # obstacle must stop the same leased escape command.
                self.put(self.front, 0)
                scan.ranges[0] = .11
                ClickGoal.manual_update(node)
                live.manual_command.assert_called_once()
                live.end.assert_called_once()
                self.assertEqual(node.manual_detail['cause'], 'rear_obstacle')


if __name__ == '__main__':
    unittest.main()
