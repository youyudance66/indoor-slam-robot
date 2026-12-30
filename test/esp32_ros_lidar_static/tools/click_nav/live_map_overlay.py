"""Republish the online SLAM map with a reversible laser-confirmed overlay."""
import math
import time
from array import array
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from map_overlay import MapOverlay, SCAN_MAX_AGE


def parts(transform):
    p, q = transform.translation, transform.rotation
    return p.x, p.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class LiveMapOverlay(Node):
    def __init__(self):
        super().__init__('live_map_overlay')
        grid_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.core = MapOverlay()
        self.raw = None
        self.pending = deque(maxlen=5)
        self.last_mask = ()
        self.last_stamp = 0
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(OccupancyGrid, '/demo_nav/map', grid_qos)
        self.create_subscription(OccupancyGrid, '/demo_nav/slam_raw_map', self.on_map, grid_qos)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_timer(.04, self.process)

    def on_map(self, msg):
        m = msg.info
        if msg.header.frame_id != 'map' or not m.width or not m.height or len(msg.data) != m.width*m.height:
            return
        p, q = m.origin.position, m.origin.orientation
        aligned = max(abs(q.x),abs(q.y),abs(q.z),abs(abs(q.w)-1.)) < 1e-6
        geometry = m.width, m.height, m.resolution, p.x, p.y, aligned
        self.core.update(geometry, msg.data)
        self.raw = msg
        self.publish(force=True)

    # 保存待处理扫描及其接收时刻，等对应的坐标变换可用再投影到地图。
    def on_scan(self, msg):
        if msg.header.frame_id == 'laser_frame' and self.core.groups:
            # Keep a short window so delayed TF can catch up without processing old scans.
            self.pending.append(msg)

    # 使用扫描发生时刻的 TF 变换；没有对应 TF 时短暂等候，过期后丢弃。只使用有效距离作为覆盖证据。
    def process(self):
        while self.pending:
            msg = self.pending[0]
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now()-stamp).nanoseconds*1e-9
            if stamp.nanoseconds <= self.last_stamp or not 0 <= age <= SCAN_MAX_AGE:
                self.pending.popleft()
                continue
            try:
                mo = parts(self.buffer.lookup_transform('map', 'odom', stamp).transform)
                ol = parts(self.buffer.lookup_transform('odom', 'laser_frame', stamp).transform)
            except TransformException:
                break
            self.pending.popleft()
            self.last_stamp = stamp.nanoseconds
            r = np.asarray(msg.ranges)
            a = msg.angle_min + msg.angle_increment*np.arange(len(r))
            if np.isfinite(a).all() and 0 <= msg.range_min < msg.range_max and math.isfinite(msg.range_max):
                valid = np.isfinite(r) & (r >= msg.range_min) & (r < msg.range_max)
                if valid.any() and all(map(math.isfinite, (*mo,*ol))):
                    self.core.observe(time.monotonic()-age, mo, ol,
                                      np.column_stack((np.cos(a[valid]),np.sin(a[valid]))), r[valid], msg.range_min)
        self.publish()

    def publish(self, force=False):
        if self.raw is None:
            return
        mask = self.core.masked(time.monotonic())
        if mask != self.last_mask:
            self.get_logger().info(f'Online map: {len(mask)} laser-confirmed free cells')
        elif not force:
            return
        self.last_mask = mask
        data = array('b', self.raw.data)
        for i in mask:
            data[i] = 0
        self.publisher.publish(OccupancyGrid(header=self.raw.header, info=self.raw.info, data=data))


if __name__ == '__main__':
    rclpy.init()
    node = LiveMapOverlay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
