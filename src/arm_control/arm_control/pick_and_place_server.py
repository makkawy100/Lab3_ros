"""Action server /pick_and_place: autonomous pick-and-place with FK arrival detection."""
import math
import time
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from builtin_interfaces.msg import Duration
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from arm_interfaces.action import PickAndPlace
from . import kinematics as kin
from .core import JOINTS, TOPIC

GRIPPER_TOPIC = '/arm_controller/gripper_command'
GRIPPER_JOINT = 'gripper_joint'          # reported by sim_state
FINGER_JOINT = 'finger_left_joint'       # reported by Gazebo (metres)
GRIPPER_OPEN, GRIPPER_CLOSED = 0.0, 1.0

APPROACH_STATUS, GRIP_STATUS, CARRY_STATUS, DROP_STATUS = 0, 1, 2, 3


class PickAndPlaceServer(Node):
    def __init__(self):
        super().__init__('pick_and_place_server')
        self.declare_parameter('tolerance_mm', 2.0)        # arrival tolerance on the FK position
        self.declare_parameter('max_joint_speed', 0.7)     # rad/s used to time each motion
        self.declare_parameter('phase_timeout', 40.0)
        self.declare_parameter('hover_height', 0.06)       # m above the pick and drop pose for the vertical approach      # seconds before a phase is aborted
        self.declare_parameter('swing_yaw', 0.7)           # rad, joint1 offset used to raise the arm beside the pick pose
        self.declare_parameter('feedback_rate', 10.0)      # Hz
        self.declare_parameter('gripper_settle', 1.2)      # s, used when no gripper_joint is reported
        self.group = ReentrantCallbackGroup()
        self.joints = None            # latest (q1..q4) from /joint_states
        self.gripper = None           # latest gripper position, if reported
        self.gripper_joint_name = None
        self.gripper_log = []
        self.traj_pub = self.create_publisher(JointTrajectory, TOPIC, 10)
        self.grip_pub = self.create_publisher(Float64, GRIPPER_TOPIC, 10)
        self.create_subscription(JointState, '/joint_states', self.on_joint_state,
                                 qos_profile_sensor_data, callback_group=self.group)
        self.server = ActionServer(
            self, PickAndPlace, '/pick_and_place', execute_callback=self.execute,
            goal_callback=self.on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.group)
        self.busy = False
        self.get_logger().info('pick_and_place action server ready on /pick_and_place')

    # ----- inputs ---------------------------------------------------------
    def on_joint_state(self, msg):
        if all(j in msg.name for j in JOINTS):
            self.joints = tuple(msg.position[msg.name.index(j)] for j in JOINTS)
        for name in (GRIPPER_JOINT, FINGER_JOINT):
            if name in msg.name:
                self.gripper_joint_name = name
                self.gripper = msg.position[msg.name.index(name)]
                self.gripper_log.append((time.monotonic(), self.gripper))
                del self.gripper_log[:-200]
                break

    def on_goal(self, goal):
        if self.busy:
            self.get_logger().warn('Rejecting goal: another pick-and-place is running')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    # ----- helpers --------------------------------------------------------
    def current_tip(self):
        return kin.fk(self.joints)

    def distance_mm(self, target):
        return int(round(1000.0 * math.dist(self.current_tip(), target)))

    def send_joint_target(self, q):
        speed = self.get_parameter('max_joint_speed').value
        delta = max(abs(a - b) for a, b in zip(q, self.joints))
        seconds = max(1.0, delta / speed)
        msg = JointTrajectory()
        msg.joint_names = list(JOINTS)
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in q]
        point.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        msg.points = [point]
        self.traj_pub.publish(msg)

    def move_to(self, goal_handle, xyz, q, status, via=()):
        """Visit the optional via points, then the target. Feedback distance is always to the target.

        A via point is a (xyz, q) pair used for a vertical approach so the open gripper
        comes straight down over the object instead of sweeping into it.
        """
        feedback = PickAndPlace.Feedback()
        feedback.status = status
        tol = self.get_parameter('tolerance_mm').value
        period = 1.0 / self.get_parameter('feedback_rate').value
        for wp_xyz, wp_q in list(via) + [(xyz, q)]:
            deadline = time.monotonic() + self.get_parameter('phase_timeout').value
            self.send_joint_target(wp_q)
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    return 'cancelled'
                feedback.distance = self.distance_mm(xyz)
                goal_handle.publish_feedback(feedback)
                if 1000.0 * math.dist(self.current_tip(), wp_xyz) <= tol:
                    break
                if time.monotonic() > deadline:
                    return 'timeout'
                time.sleep(period)
            else:
                return 'shutdown'
        time.sleep(0.35)
        return 'arrived'

    def gripper_settled(self, since, closed):
        """True when the gripper has reached the target region and stopped changing."""
        elapsed = time.monotonic() - since
        if elapsed >= 2.0:
            return True
        if elapsed < 0.7 or self.gripper is None:
            return False
        if self.gripper_joint_name == FINGER_JOINT:
            if closed and self.gripper < 0.012:
                return False
            if not closed and self.gripper > 0.003:
                return False
        else:
            if closed and self.gripper < 0.85:
                return False
            if not closed and self.gripper > 0.05:
                return False
        recent = [v for t, v in self.gripper_log if t >= time.monotonic() - 0.5]
        return len(recent) > 3 and max(recent) - min(recent) < 0.0005

    def move_gripper(self, goal_handle, closed, status):
        feedback = PickAndPlace.Feedback()
        feedback.status, feedback.distance = status, 0
        self.grip_pub.publish(Float64(data=GRIPPER_CLOSED if closed else GRIPPER_OPEN))
        period = 1.0 / self.get_parameter('feedback_rate').value
        started = time.monotonic()
        deadline = started + self.get_parameter('phase_timeout').value
        settle_until = started + self.get_parameter('gripper_settle').value
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return 'cancelled'
            goal_handle.publish_feedback(feedback)
            if self.gripper is not None:
                if self.gripper_settled(started, closed):
                    return 'done'
            elif time.monotonic() >= settle_until:     # no gripper state available: dwell
                return 'done'
            if time.monotonic() > deadline:
                return 'timeout'
            time.sleep(period)
        return 'shutdown'

    # ----- the state machine ---------------------------------------------
    def execute(self, goal_handle):
        self.busy = True
        result = PickAndPlace.Result()
        try:
            result.success = self.run(goal_handle)
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
            elif result.success:
                goal_handle.succeed()
            else:
                goal_handle.abort()
        finally:
            self.busy = False
        return result

    def run(self, goal_handle):
        req = goal_handle.request
        pick = (req.pick_pose.position.x, req.pick_pose.position.y, req.pick_pose.position.z)
        drop = (req.drop_pose.position.x, req.drop_pose.position.y, req.drop_pose.position.z)
        if self.joints is None:
            for _ in range(50):                      # wait up to 5 s for /joint_states
                if self.joints is not None:
                    break
                time.sleep(0.1)
            if self.joints is None:
                self.get_logger().error('No /joint_states received, aborting')
                return False
        # Solve both poses before moving anything, so an unreachable drop pose
        # does not leave the arm holding an object halfway.
        try:
            q_pick, q_drop = kin.ik(*pick), kin.ik(*drop)
        except kin.IKError as err:
            self.get_logger().error('Unreachable target, goal aborted: %s' % err)
            return False
        h = self.get_parameter('hover_height').value
        def approach(p):
            """Via point: straight above the target if the arm can reach it, else the same
            height further out along the radius (the brief's pick pose is near the top of the
            workspace, where there is no room above it)."""
            r, ang = math.hypot(p[0], p[1]), math.atan2(p[1], p[0])
            for cand in ((p[0], p[1], p[2] + h),
                         ((r + h) * math.cos(ang), (r + h) * math.sin(ang), p[2])):
                try:
                    return [(cand, kin.ik(*cand))]
                except kin.IKError:
                    continue
            return []                                  # no via point: go direct
        via_pick, via_drop, via_lift = approach(pick), approach(drop), approach(pick)
        # From the home pose the upper arm sweeps through the vertical plane of a high pick pose, so a
        # raised object or its support can be in the way. Turn joint1 away first, raise the arm there,
        # then turn back to the approach point. The swing goes toward the drop side.
        if via_pick:
            q_via = via_pick[0][1]
            side = 1.0 if math.atan2(drop[1], drop[0]) >= math.atan2(pick[1], pick[0]) else -1.0
            q1_swing = max(-kin.LIMIT, min(kin.LIMIT, q_pick[0] + side * self.get_parameter('swing_yaw').value))
            q_a = (q1_swing,) + tuple(self.joints[1:4])
            q_b = (q1_swing,) + tuple(q_via[1:])
            via_pick = [(kin.fk(q_a), q_a), (kin.fk(q_b), q_b)] + via_pick
        deg = lambda q: [round(math.degrees(v), 1) for v in q]
        self.get_logger().info('IK pick %s deg, drop %s deg' % (deg(q_pick), deg(q_drop)))

        steps = [
            ('moving to object', lambda: self.move_to(goal_handle, pick, q_pick, APPROACH_STATUS, via_pick)),
            ('gripping the object', lambda: self.move_gripper(goal_handle, True, GRIP_STATUS)),
            ('moving the object', lambda: self.move_to(goal_handle, drop, q_drop, CARRY_STATUS, via_lift + via_drop)),
            ('dropping the object', lambda: self.move_gripper(goal_handle, False, DROP_STATUS)),
        ]
        for name, step in steps:
            self.get_logger().info('Phase: %s' % name)
            outcome = step()
            if outcome not in ('arrived', 'done'):
                self.get_logger().error('Phase "%s" ended with %s' % (name, outcome))
                return False
        self.get_logger().info('Pick and place complete')
        return True


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlaceServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
