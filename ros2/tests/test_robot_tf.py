"""Test live TF composition from an isolated ROS graph without hardware."""
import math
from pathlib import Path
import subprocess
import sys
import time
import unittest

from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


class RobotFramesTest(unittest.TestCase):
    def test_mount_is_static_and_composes_at_the_original_odom_stamp(self):
        tools = Path(__file__).resolve().parents[1] / 'frames'
        mount = tools.parent / 'config' / 'laser_mount.yaml'
        with subprocess.Popen([sys.executable, '-B', str(tools / 'robot_tf.py'),
                               '--ros-args', '--params-file', str(mount)],
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True) as child:
            rclpy.init()
            node = rclpy.create_node('robot_tf_test_fixture')
            try:
                pub = node.create_publisher(Odometry, '/odom', qos_profile_sensor_data)
                buf = Buffer()
                listener = TransformListener(buf, node, spin_thread=False)
                msg = Odometry()
                msg.header.frame_id = 'odom'
                msg.child_frame_id = 'base_link'
                # An old stamp makes an accidental substitution of the current clock detectable.
                msg.header.stamp = Time(nanoseconds=node.get_clock().now().nanoseconds - 3_000_000_000).to_msg()
                msg.pose.pose.position.x = .405
                msg.pose.pose.position.y = -.112
                msg.pose.pose.orientation.z = math.sin(.6 / 2)
                msg.pose.pose.orientation.w = math.cos(.6 / 2)
                sample_time = Time.from_msg(msg.header.stamp)
                end = time.monotonic() + 6
                while time.monotonic() < end:
                    if child.poll() is not None:
                        self.fail(child.communicate()[0])
                    pub.publish(msg)
                    rclpy.spin_once(node, timeout_sec=.05)
                    if buf.can_transform('odom', 'laser_frame', sample_time):
                        break
                fixed = buf.lookup_transform('base_link', 'laser_frame', Time())
                self.assertAlmostEqual(fixed.transform.translation.z, .10)
                # Current mount calibration rotates the sensor X axis by 170 degrees.
                mount_yaw = math.radians(170)
                q = fixed.transform.rotation
                self.assertAlmostEqual(1 - 2 * q.z**2, math.cos(mount_yaw))
                self.assertAlmostEqual(2 * q.w * q.z, math.sin(mount_yaw))
                result = buf.lookup_transform('odom', 'laser_frame', sample_time)
                self.assertEqual(result.header.stamp, msg.header.stamp)
                self.assertAlmostEqual(result.transform.translation.x, .405)
                self.assertAlmostEqual(result.transform.translation.y, -.112)
                self.assertAlmostEqual(result.transform.translation.z, .10)
                q = result.transform.rotation
                self.assertAlmostEqual(1 - 2 * q.z**2, math.cos(.6 + mount_yaw))
                self.assertAlmostEqual(2 * q.w * q.z, math.sin(.6 + mount_yaw))
                listener.unregister()
                print('Resolved odom -> base_link -> laser_frame at fixture timestamp; z=0.10 m', flush=True)
            finally:
                node.destroy_node()
                rclpy.try_shutdown()
                if child.poll() is None:
                    child.terminate()
                    child.wait(4)


if __name__ == '__main__':
    unittest.main()
