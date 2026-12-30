"""Isolated ROS regression: the same corrected grid reaches both Nav2 costmaps."""
import math
import os
import socket
import subprocess
import sys
import tempfile
import time
from array import array
from pathlib import Path

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster


class Fixture(Node):
    def __init__(self):
        super().__init__('map_overlay_fixture')
        self.cell, self.wall, self.unknown = 25*50+36, 25*50+47, 12*50+12
        self.grids = {}
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.raw_pub = self.create_publisher(OccupancyGrid, '/demo_nav/slam_raw_map', qos)
        self.scan_pub = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.tf = StaticTransformBroadcaster(self)
        self.poses = [TransformStamped() for _ in range(3)]
        for t, (parent, child) in zip(self.poses, [('map','odom'),('odom','base_link'),('base_link','laser_frame')]):
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.rotation.w = 1.
        self.tf.sendTransform(self.poses)
        for name, path in [('raw','slam_raw_map'), ('map','map'), ('local','local_costmap/costmap'),
                           ('global','global_costmap/costmap')]:
            self.create_subscription(OccupancyGrid, f'/demo_nav/{path}', lambda msg,k=name: self.store(k,msg), qos)
        self.raw = OccupancyGrid()
        self.raw.header.frame_id = 'map'
        g = self.raw.info
        g.width = g.height = 50
        g.resolution = .02
        g.origin.position.x = g.origin.position.y = -.5
        g.origin.orientation.w = 1.
        self.raw.data = array('b', [0])*2500
        for y in range(6,43):
            self.raw.data[y*50+47] = 100
        self.raw.data[self.cell], self.raw.data[self.unknown] = 100, -1

    def store(self, name, msg):
        if msg.info.width == 50 and msg.info.height == 50:
            self.grids[name] = msg

    def scan(self, mode):
        if mode == 'silent':
            return
        m = LaserScan()
        m.header.frame_id = 'laser_frame'
        m.header.stamp = self.get_clock().now().to_msg()
        if mode == 'stale':
            m.header.stamp.sec -= 1
        m.angle_min, m.angle_max, m.angle_increment = -math.pi, math.pi, math.tau/360
        m.range_min, m.range_max = .1, 8.
        m.ranges = [math.inf]*361
        for angle in (2,) if mode == 'hit' else range(-15,16):
            m.ranges[180+angle] = .23 if mode == 'hit' else .7 if mode != 'empty' else math.inf
        if mode == 'side_only':
            m.ranges = [math.inf]*361
            m.ranges[270] = .7
        self.scan_pub.publish(m)

    def phase(self, mode, seconds, x=0., yaw=0.):
        self.poses[2].transform.translation.x = x
        self.poses[0].transform.rotation.z = math.sin(yaw/2)
        self.poses[0].transform.rotation.w = math.cos(yaw/2)
        self.tf.sendTransform(self.poses)
        due = time.monotonic()+seconds
        next_scan, next_map = 0., 0.
        while time.monotonic() < due:
            now = time.monotonic()
            if now >= next_scan:
                self.scan(mode)
                next_scan = now+.08
            if now >= next_map:
                self.raw.header.stamp = self.get_clock().now().to_msg()
                self.raw_pub.publish(self.raw)
                next_map = now+.18
            rclpy.spin_once(self, timeout_sec=.025)
        data = {k:m.data[self.cell] for k,m in self.grids.items()}
        print(mode, x, data, flush=True)
        assert data.keys() == {'raw','map','local','global'}, data
        assert all(m.data[self.wall] == 100 and m.data[self.unknown] == -1 for m in self.grids.values())
        assert data['raw'] == 100
        return data['map'],data['local'],data['global']


def main():
    if {name for _, name in socket.if_nameindex()} != {'lo'}:
        raise RuntimeError('Run only in a private network with loopback')
    for key in ('ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE', 'CYCLONEDDS_URI'):
        os.environ.pop(key, None)
    os.environ.update(ROS_DOMAIN_ID='97', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    here = Path(__file__).resolve().parents[1] / 'navigation'
    out = Path(tempfile.mkdtemp(prefix='ros-overlay-check.'))
    print(f'Fixture logs: {out}', flush=True)
    config = out/'params.yaml'
    subprocess.run([sys.executable, '-B', str(here/'make_params.py'), str(config), '-', 'live-slam'], check=True)
    ros = Path('/opt/ros/humble/lib')
    ns = ['--ros-args', '-r', '__ns:=/demo_nav']
    configured = [*ns, '--params-file', str(config)]
    commands = {
        'overlay': [sys.executable, '-Bu', str(here/'live_map_overlay.py')],
        'planner': [str(ros/'nav2_planner/planner_server'), *configured],
        'controller': [str(ros/'nav2_controller/controller_server'), *configured],
        'lifecycle': [str(ros/'nav2_lifecycle_manager/lifecycle_manager'), *ns,
                      '-p', 'autostart:=true', '-p', 'node_names:=[planner_server,controller_server]'],
    }
    children = []
    rclpy.init()
    node = Fixture()
    try:
        for label, command in commands.items():
            with (out/f'{label}.log').open('wb') as log:
                children.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT))
        assert node.phase('hit', 3.) == (100,100,100)
        assert node.phase('empty', .7) == (100,100,100)
        assert node.phase('stale', .7) == (100,100,100)
        assert node.phase('free', 1.) == (0,0,0)
        assert node.phase('silent', .6) == (0,0,0)
        assert node.phase('silent', 1.7) == (100,100,100)
        assert node.phase('free', 1.) == (0,0,0)
        assert node.phase('hit', .6) == (100,100,100)
        assert node.phase('free', .8, x=.16) == (100,100,100)  # 6 cm from the laser
        assert node.phase('free', .8, x=-.15) == (0,0,0)
        node.raw.data[node.cell+1] = -1  # The candidate island gains an unknown neighbor.
        assert node.phase('free', 3.4, x=.16) == (0,0,0)  # In the blind zone, no new free proof.
        assert node.grids['map'].data[node.cell+1] == -1
        assert node.phase('free', .8, x=.16, yaw=.13) == (0,0,0)  # Reproject earlier rays in the blind zone.
        assert node.phase('side_only', .8, x=.16, yaw=.40) == (100,100,100)  # Large relocalization.
        assert node.phase('hit', .7) == (100,100,100)
        assert node.phase('free', 1.) == (0,0,0)
        node.raw.info.origin.position.x += .006  # Fractional-cell regrid within recorded evidence.
        new_cell = node.cell+7
        node.raw.data[new_cell] = 100  # Not part of the prior cleared area.
        map_cost, local_cost, global_cost = node.phase('silent', .6)
        # A nearby new obstacle may add an inflation gradient, but the old
        # cell must stay free in the base map and outside lethal inflation.
        assert map_cost == 0 and 0 <= local_cost < 99 and 0 <= global_cost < 99
        assert all(node.grids[k].data[new_cell] == 100 for k in ('raw','map','local','global'))
        assert all(p.poll() is None for p in children)
        print('PASS: overlay and both costmaps clear and restore based on valid lidar evidence.')
    finally:
        for child in reversed(children):
            if child.poll() is None:
                child.terminate()
        for child in children:
            try:
                child.wait(timeout=2)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
