"""Exercise the live AMCL startup with no ROS link to the real robot.

In WSL (after sourcing Humble), run in `unshare -Urn` with loopback up.
Pass --slam for the online mapping path, or a map for the saved-map path.
"""
import json
import math
import os
import socket
from pathlib import Path
import subprocess
import sys
import tempfile
import time

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker
import yaml

PROJECT = Path(__file__).resolve().parents[1]
HERE = PROJECT / 'navigation'


class Fixture(Node):
    def __init__(self, online=False):
        super().__init__('live_localization_fixture')
        self.odom = self.create_publisher(Odometry, '/odom', qos_profile_sensor_data)
        self.scan = self.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.init = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.events = []
        self.online = online
        self.x = 0.0
        self.maps = []
        self.commands = []
        self.costmap = None
        self.marker = None
        self.blocked = False
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/nav_click/status', lambda msg: self.events.append(json.loads(msg.data)), latched)
        self.create_subscription(TwistStamped, '/robot/cmd_vel_stamped', self.commands.append, qos_profile_sensor_data)
        self.create_subscription(Costmap, '/demo_nav/local_costmap/costmap_raw', self.on_costmap, latched)
        self.create_subscription(Marker, '/robot/rviz_arrow', self.on_marker, latched)
        self.create_subscription(OccupancyGrid, '/demo_nav/map', self.on_map, latched)
        self.create_timer(.05, self.publish_sensors)

    def on_map(self, msg):
        origin = msg.info.origin.position
        self.maps.append((msg.info.width, msg.info.height, origin.x, origin.y, msg.data.tobytes()))

    def mapped_room(self, scan):
        # The long wall is initially outside the synthetic lidar's range.
        # The fixture can reveal it by shifting the simulated odometry and scan.
        scan.range_max = 1.6
        ranges = []
        for i in range(360):
            angle = scan.angle_min + i * scan.angle_increment + math.pi
            c, s = math.cos(angle), math.sin(angle)
            along = ((1.95 - self.x) / c if c > 1e-5 else
                     (-.65 - self.x) / c if c < -1e-5 else math.inf)
            across = .65 / abs(s) if abs(s) > 1e-5 else math.inf
            ranges.append(min(along, across, scan.range_max))
        return ranges

    def on_costmap(self, msg):
        self.costmap = {index for index, cost in enumerate(msg.data) if cost == 254}

    def on_marker(self, msg):
        self.marker = msg

    def publish_sensors(self):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.orientation.w = 1.0
        self.odom.publish(odom)
        scan = LaserScan()
        scan.header.stamp = odom.header.stamp
        scan.header.frame_id = 'laser_frame'
        scan.angle_min = -math.pi
        scan.angle_increment = math.tau / 360
        scan.angle_max = scan.angle_min + 359 * scan.angle_increment
        scan.range_min, scan.range_max = .05, 7.0
        scan.ranges = ([.25] * 8 + [3.0] * 344 + [.25] * 8 if self.blocked else [3.0] * 360)
        if self.online:
            scan.ranges = self.mapped_room(scan)
        self.scan.publish(scan)

    def wait(self, check, children, seconds=12):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            if any(child.poll() is not None for child in children):
                raise RuntimeError('Fixture process exited')
            if check():
                return
            rclpy.spin_once(self, timeout_sec=.05)
        raise RuntimeError(f'Fixture timed out; latest navigation events: {self.events[-5:]}')

    def initialize(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.y = -.10
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = msg.pose.covariance[7] = .0025
        msg.pose.covariance[35] = .01
        self.init.publish(msg)


def main():
    if {name for _, name in socket.if_nameindex()} != {'lo'}:
        raise RuntimeError('Run only in a private network containing loopback')
    os.environ.update(ROS_DOMAIN_ID='97', ROS_LOCALHOST_ONLY='1', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    for key in ('ROS_DISCOVERY_SERVER', 'FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE'):
        os.environ.pop(key, None)
    online = sys.argv[1:] == ['--slam']
    map_path = Path(sys.argv[1] if len(sys.argv) > 1 and not online else PROJECT/'build/hand_push_20261201_190936/hand_push_map.yaml')
    out = Path(tempfile.mkdtemp(prefix='click-live-localization-test.'))
    print(f'Fixture logs: {out}', flush=True)
    layout = yaml.safe_load((HERE/'demo.rviz').read_text())['Visualization Manager']
    displays = {d['Class']: d for d in layout['Displays'] if d['Class'] != 'rviz_default_plugins/Map'}
    assert displays['rviz_default_plugins/Marker']['Topic']['Value'] == '/robot/rviz_arrow'
    assert displays['rviz_default_plugins/LaserScan']['Topic']['Value'] == '/scan'
    assert displays['rviz_default_plugins/LaserScan']['Topic']['Reliability Policy'] == 'Best Effort'
    rclpy.init(args=[])
    node = Fixture(online)
    children = []
    try:
        for name, command in (
            ('tf', [sys.executable, '-B', str(PROJECT/'frames'/'robot_tf.py'), '--ros-args',
                    '--params-file', str(PROJECT/'config/laser_mount.yaml')]),
            ('nav', ['bash', str(HERE/'run.sh'), 'live-slam' if online else 'live',
                     '-' if online else str(map_path), '--no-rviz', str(out), '--observe-only']),
        ):
            with (out/(name+'.log')).open('wb') as log:
                children.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT))
        if online:
            node.wait(lambda: any(event['event'] == 'ready' for event in node.events)
                      and node.maps and node.marker is not None, children)
            assert node.init.get_subscription_count() == 0
            assert node.buffer.can_transform('map', 'base_link', rclpy.time.Time())
            initial = node.maps[-1]
            count = len(node.maps)
            from_here = len(node.events)
            node.wait(lambda: len(node.maps) >= count + 2, children)
            assert node.maps[-1] == initial
            assert not any('costmap' in event.get('pending', []) for event in node.events[from_here:])
            node.x = .55
            node.wait(lambda: node.maps[-1] != initial, children)
            assert not node.commands and not any(out.glob('request-*.json'))
            print(f'PASS: live SLAM -> ready without initial pose; map updated ({len(node.maps)} samples); '
                  'repeat publications kept the costmap; no motor commands.')
            return
        node.wait(lambda: node.init.get_subscription_count() == 1 and node.marker is not None
                  and node.buffer.can_transform('odom', 'laser_frame', rclpy.time.Time())
                  and node.scan.get_subscription_count() >= 2, children)
        assert node.marker.type == Marker.ARROW and node.marker.header.frame_id == 'base_link'
        assert not node.buffer.can_transform('map', 'base_link', rclpy.time.Time())
        node.initialize()
        node.wait(lambda: any(event['event'] == 'ready' for event in node.events)
                  and node.costmap is not None, children)
        assert node.buffer.can_transform('map', 'base_link', rclpy.time.Time())
        clear = node.costmap
        node.blocked = True
        node.wait(lambda: bool(node.costmap - clear), children, seconds=5)
        marked = node.costmap - clear
        node.blocked = False
        node.wait(lambda: not (node.costmap & marked), children, seconds=5)
        assert not node.commands and not any(out.glob('request-*.json'))
        print(f'PASS: one initial pose -> AMCL TF -> ready; heading marker; lidar added and cleared {len(marked)} costmap cells; no motor commands.')
    finally:
        (out/'finish').touch()
        for child in reversed(children):
            try:
                if child is children[0]:
                    child.terminate()
                child.wait(timeout=4)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
