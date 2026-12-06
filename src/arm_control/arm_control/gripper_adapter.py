"""Map the normalised gripper command (0 open, 1 closed) to the Gazebo finger controllers.

The server publishes /arm_controller/gripper_command. In Gazebo both fingers listen to
/sim/gripper/cmd_pos (finger travel in metres). The closed command asks for more travel
than a 30 mm object allows, so the fingers keep squeezing the object instead of stopping early.
When publish_joint_states is True (used by MoveIt launches), also publishes finger_left_joint
and finger_right_joint on /joint_states so RViz2 renders the gripper.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

TRAVEL_CLOSED = 0.03        # m, the prismatic limit of each finger


class GripperAdapter(Node):
    def __init__(self):
        super().__init__('arm_gripper_adapter')
        self.declare_parameter('publish_joint_states', False)
        self.pub = self.create_publisher(Float64, '/sim/gripper/cmd_pos', 10)
        self.create_subscription(Float64, '/arm_controller/gripper_command', self.receive, 10)
        self.finger_pos = [0.0, 0.0]
        self.target = 0.0
        self.has_gz = False
        self.create_timer(0.05, self.publish_cmd)
        if self.get_parameter('publish_joint_states').value:
            self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
            self.create_subscription(JointState, '/sim/gz_joint_states', self.on_gz_js, qos_profile_sensor_data)
            self.create_timer(0.05, self.publish_fingers)

    def receive(self, msg):
        self.target = TRAVEL_CLOSED * min(1.0, max(0.0, msg.data))
        self.pub.publish(Float64(data=self.target))

    def publish_cmd(self):
        self.pub.publish(Float64(data=self.target))

    def on_gz_js(self, msg):
        if 'finger_left_joint' in msg.name and 'finger_right_joint' in msg.name:
            self.finger_pos = [
                msg.position[msg.name.index('finger_left_joint')],
                msg.position[msg.name.index('finger_right_joint')],
            ]
            self.has_gz = True

    def publish_fingers(self):
        if not self.has_gz:
            step = 0.005
            self.finger_pos = [
                p + max(-step, min(step, self.target - p)) for p in self.finger_pos
            ]
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        out.name = ['finger_left_joint', 'finger_right_joint']
        out.position = list(self.finger_pos)
        self.js_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = GripperAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
