"""Exercise the cart's turning and travel envelope against 2 cm costmap cells."""
import unittest

from geometry_msgs.msg import Transform, Vector3
from nav2_msgs.msg import Costmap

from click_goal import manual_block_at, sweep_block_at
from obstacle_recovery import forward_entry_clear


def aisle(half_width, wall_cost=254):
    grid = Costmap()
    meta = grid.metadata
    meta.size_x = meta.size_y = 32
    meta.resolution = .02
    meta.origin.position.x, meta.origin.position.y = -.32, -.31
    meta.origin.orientation.w = 1.
    grid.data = [wall_cost if abs(-.30+j*.02) > half_width else 0
                 for j in range(meta.size_y) for _ in range(meta.size_x)]
    return grid


def pose(y=0.):
    tf = Transform(translation=Vector3(y=y))
    tf.rotation.w = 1.
    return tf


class ClearanceTest(unittest.TestCase):
    def test_centered_in_14_cm_aisle(self):
        # Walls start at +/-70 mm. The old 72.4 mm envelope blocked this footprint.
        grid = aisle(.065)
        for speed in (0., .06, -.06):
            self.assertIsNone(manual_block_at(grid, pose(), speed))
            self.assertEqual(manual_block_at(grid, pose(.011), speed)['cause'], 'occupied_cell')

    def test_unobserved_aisle_edge_still_blocks(self):
        self.assertEqual(manual_block_at(aisle(.065, wall_cost=255), pose(.011), .06)['cause'], 'unknown_cell')


class ForwardEntryTest(unittest.TestCase):
    def test_planned_path_does_not_override_local_obstacle(self):
        grid = aisle(1.)
        path = [(0., 0.), (.12, 0.), (.20, 0.)]
        def blocked(x, y, dx, dy):
            return sweep_block_at(grid, x, y, dx, dy) is not None
        self.assertTrue(forward_entry_clear(path, 0., 0., blocked))
        index = int(.31/.02)*grid.metadata.size_x+int((.115+.32)/.02)
        for cost in (254, 255):
            grid.data[index] = cost
            self.assertFalse(forward_entry_clear(path, 0., 0., blocked))

    def test_checks_lookahead_shortcut_as_well_as_route_segments(self):
        # All segments pass; the direct approach across the inside of the turn fails.
        path = [(0., 0.), (0., .055), (.12, .055)]
        self.assertFalse(forward_entry_clear(path, 0., 0., lambda x,y,dx,dy: dx != 0. and dy != 0.))
        self.assertFalse(forward_entry_clear(path, -.09, 0., lambda *args: False))


if __name__ == '__main__':
    unittest.main()
