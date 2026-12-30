"""Small heading arrow shared by the live and saved robot map views."""
from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker


def publish_robot_arrow(node, *, repeat=False):
    publisher = node.create_publisher(
        Marker, '/robot/rviz_arrow',
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    arrow = Marker()
    arrow.header.frame_id = 'base_link'
    arrow.ns = 'robot_heading'
    arrow.type = Marker.ARROW
    arrow.action = Marker.ADD
    arrow.pose.orientation.w = 1.0
    arrow.frame_locked = True
    # Center the compact symbol on the base frame; positive X points forward.
    arrow.points = [Point(x=-0.02, z=0.02), Point(x=0.035, z=0.02)]
    arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.008, 0.032, 0.041
    arrow.color.r, arrow.color.g, arrow.color.b, arrow.color.a = 1.0, 0.12, 0.14, 1.0
    publisher.publish(arrow)
    if repeat:
        # RViz may drop the first message before the dynamic map TF is known.
        node.create_timer(.25, lambda: publisher.publish(arrow))
    return publisher
