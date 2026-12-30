"""Broadcast the measured lidar mount and convert /odom messages to TF."""
import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

from robot_arrow import publish_robot_arrow


class RobotFrames(Node):
    def __init__(self):
        super().__init__('robot_frames')
        keys = ('laser_x_m', 'laser_y_m', 'laser_z_m', 'laser_yaw_deg')
        x, y, z, yaw = (self.declare_parameter(key, rclpy.Parameter.Type.DOUBLE).value for key in keys)
        if any(value is None or not math.isfinite(value) for value in (x, y, z, yaw)) or z < 0:
            raise ValueError('Set the finite laser mount parameters with --params-file')

        self.static_tf = StaticTransformBroadcaster(self)
        self.odom_tf = TransformBroadcaster(self)
        publish_robot_arrow(self, repeat=True)
        callback = self.on_odom
        if self.declare_parameter('imu_trial', False).value:
            from imu_trial_odom import TrialOdom
            self.trial = TrialOdom(self, self.on_odom)
            callback = self.trial.odom
        self.sub = self.create_subscription(Odometry, '/odom', callback, qos_profile_sensor_data)
        self.reported_odom = False
        mount = TransformStamped()
        mount.header.stamp = self.get_clock().now().to_msg()
        mount.header.frame_id = 'base_link'
        mount.child_frame_id = 'laser_frame'
        t = mount.transform.translation
        t.x, t.y, t.z = x, y, z
        half_yaw = math.radians(yaw) / 2
        mount.transform.rotation.z = math.sin(half_yaw)
        mount.transform.rotation.w = math.cos(half_yaw)
        self.static_tf.sendTransform(mount)
        print(f'Robot TF ready: laser xyz=({x}, {y}, {z}) m, yaw={yaw} deg', flush=True)

    # 用底板里程计的源时间发 odom 到车体的变换；map 到 odom 由 SLAM 发布，雷达外参是固定变换。
    def on_odom(self, msg):
        if (msg.header.frame_id, msg.child_frame_id) != ('odom', 'base_link'):
            return
        if msg.header.stamp.sec == msg.header.stamp.nanosec == 0:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        quat = (q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in (p.x, p.y, p.z, *quat)):
            return
        if not math.isclose(sum(v * v for v in quat), 1.0, abs_tol=1e-3):
            return
        tf = TransformStamped()
        tf.header = msg.header
        tf.child_frame_id = msg.child_frame_id
        tf.transform.translation.x = p.x
        tf.transform.translation.y = p.y
        tf.transform.translation.z = p.z
        tf.transform.rotation = q
        self.odom_tf.sendTransform(tf)
        if not self.reported_odom:
            print('Published stamped odom TF', flush=True)
            self.reported_odom = True


def main():
    rclpy.init()
    node = None
    try:
        node = RobotFrames()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
