"""Publish RViz2 markers for the pick-and-place cube, stand, and drop zone."""
import math
import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, Quaternion
from tf2_msgs.msg import TFMessage
from visualization_msgs.msg import Marker, MarkerArray

CUBE_INIT_POS = (0.16, -0.08, 0.015)
CUBE_INIT_YAW = math.atan2(CUBE_INIT_POS[1], CUBE_INIT_POS[0])
DROP_POS = (0.2, 0.1, 0.001)


class SceneMarkers(Node):
    """Publishes visualization markers matching the Gazebo pick-and-place scene."""

    def __init__(self):
        super().__init__('scene_markers')
        self.cube_pos = Point(x=CUBE_INIT_POS[0], y=CUBE_INIT_POS[1], z=CUBE_INIT_POS[2])
        self.cube_rot = Quaternion(x=0.0, y=0.0, z=math.sin(CUBE_INIT_YAW / 2.0), w=math.cos(CUBE_INIT_YAW / 2.0))
        self.pub = self.create_publisher(MarkerArray, '/visualization_marker_array', 10)
        self.create_subscription(TFMessage, '/sim/world_poses', self.on_poses, 10)
        self.create_timer(0.2, self.publish_markers)

    def on_poses(self, msg):
        """Update the cube pose from Gazebo's bridged dynamic poses and publish immediately."""
        for tf in msg.transforms:
            if tf.child_frame_id == 'pick_object':
                t = tf.transform.translation
                r = tf.transform.rotation
                self.cube_pos = Point(x=t.x, y=t.y, z=t.z)
                self.cube_rot = Quaternion(x=r.x, y=r.y, z=r.z, w=r.w)
                self.publish_markers()
                break

    def _make_marker(self, marker_id, marker_type, pos, scale, rgba, rot=None):
        m = Marker()
        m.header.frame_id = 'base_link'
        m.header.stamp = Time(sec=0, nanosec=0)
        m.ns = 'pick_and_place_scene'
        m.id = marker_id
        m.type = marker_type
        m.action = Marker.ADD
        m.pose.position = pos
        m.pose.orientation = rot if rot is not None else Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
        m.scale.x, m.scale.y, m.scale.z = scale
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        return m

    def publish_markers(self):
        """Publish live cube and drop marker for RViz2."""
        arr = MarkerArray()
        arr.markers = [
            self._make_marker(
                3, Marker.CUBE,
                self.cube_pos,
                (0.03, 0.03, 0.03),
                (0.95, 0.15, 0.15, 1.0),
                self.cube_rot,
            ),
            self._make_marker(
                4, Marker.CUBE,
                Point(x=DROP_POS[0], y=DROP_POS[1], z=DROP_POS[2]),
                (0.05, 0.05, 0.002),
                (0.2, 0.75, 0.3, 1.0),
            ),
        ]
        self.pub.publish(arr)


def main(args=None):
    rclpy.init(args=args)
    node = SceneMarkers()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
