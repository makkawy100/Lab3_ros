"""Lightweight kinematic stand-in for the Gazebo arm, for machines without Gazebo.

It follows /arm_controller/joint_trajectory with the same interpolation as sim_adapter
(core.Motion) and publishes /joint_states, including a gripper_joint that ramps between
0 (open) and 1 (closed). It does not simulate dynamics or contacts.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory
from .core import Motion, JOINTS, TOPIC, from_message
from .pick_and_place_server import GRIPPER_TOPIC, GRIPPER_JOINT


class SimState(Node):
    def __init__(self):
        super().__init__('arm_sim_state')
        self.motion, self.gripper, self.grip_target = Motion(), 0.0, 0.0
        self.rate = 50.0
        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.create_subscription(JointTrajectory, TOPIC, self.on_traj, 10)
        self.create_subscription(Float64, GRIPPER_TOPIC, self.on_grip, 10)
        self.create_timer(1.0 / self.rate, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_traj(self, msg):
        try:
            self.motion.command(from_message(msg), self.now())
        except ValueError as err:
            self.get_logger().error(str(err))

    def on_grip(self, msg):
        self.grip_target = min(1.0, max(0.0, msg.data))

    def tick(self):
        step = 1.0 / self.rate / 0.8                 # gripper takes 0.8 s end to end
        self.gripper += max(-step, min(step, self.grip_target - self.gripper))
        out = JointState()
        out.header.stamp = self.get_clock().now().to_msg()
        finger_pos = 0.03 * self.gripper
        out.name = list(JOINTS) + [GRIPPER_JOINT, 'finger_left_joint', 'finger_right_joint']
        out.position = list(self.motion.sample(self.now())) + [self.gripper, finger_pos, finger_pos]
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SimState()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
