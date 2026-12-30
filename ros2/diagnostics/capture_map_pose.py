"""Record map -> base_link from the live SLAM graph once a map exists."""
import argparse
import json
import math
from pathlib import Path
import time

from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, required=True)
    args = parser.parse_args()
    rclpy.init(args=[])
    node = rclpy.create_node('record_map_robot_pose')
    frames = Buffer()
    listener = TransformListener(frames, node)
    mapping = []

    def on_map(msg):
        if msg.header.frame_id == 'map' and msg.info.width and msg.info.height:
            mapping[:] = [msg.info]

    sub = node.create_subscription(OccupancyGrid, '/map', on_map,
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    fail = 'No nonempty map received'
    try:
        deadline = time.monotonic() + 18.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if not mapping:
                continue
            try:
                pose = frames.lookup_transform('map', 'base_link', Time())
            except TransformException as exc:
                fail = str(exc)
                continue
            stamp = Time.from_msg(pose.header.stamp).nanoseconds
            age = (node.get_clock().now().nanoseconds - stamp) / 1e9
            t, q = pose.transform.translation, pose.transform.rotation
            xyz, xyzw = [t.x, t.y, t.z], [q.x, q.y, q.z, q.w]
            if not (-.1 <= age <= 1.0 and all(map(math.isfinite, xyz + xyzw)) and
                    math.isclose(sum(v*v for v in xyzw), 1.0, abs_tol=1e-3)):
                fail = f'Missing fresh, valid transform (age={age:.3f} s)'
                continue
            info = mapping[0]
            result = dict(frame_id='map', child_frame_id='base_link', stamp_ns=stamp,
                          tf_age_s=age, xyz_m=xyz, quat_xyzw=xyzw,
                          map_size=[info.width, info.height], map_resolution_m=info.resolution)
            args.out.write_text(json.dumps(result, indent=2)+'\n', encoding='utf-8')
            print(json.dumps(result), flush=True)
            return
        raise RuntimeError(f'Could not record robot pose: {fail}')
    finally:
        node.destroy_subscription(sub)
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
