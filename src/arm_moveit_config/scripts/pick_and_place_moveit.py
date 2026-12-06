#!/usr/bin/env python3
"""Pick and place through MoveIt 2: plan with move_group (OMPL + KDL), execute on the arm controller.

Each waypoint is a position-only goal for the tool_tip frame (four joints cannot reach a full pose).
The sequence is: approach above (or outside) the pick, pick, lift, hover above drop, drop. The gripper command is
published on /arm_controller/gripper_command (used by the Gazebo gripper adapter; the mock
hardware run has no gripper).
"""
import math
import sys
import time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from arm_control import kinematics as kin
from moveit_msgs.msg import (Constraints, JointConstraint, PositionConstraint, MotionPlanRequest,
                             PlanningOptions, BoundingVolume, MoveItErrorCodes)
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Float64

SWING = 0.7      # rad, joint1 offset used to raise the arm beside the pick pose
USE_SIM_TIME = '--sim-time' in sys.argv      # Gazebo runs slower than wall time here, so wait in simulated seconds
PICK, DROP, HOVER = (0.16, -0.08, 0.008), (0.2, 0.1, 0.04), 0.06
CODES = {v: k for k, v in vars(MoveItErrorCodes).items() if k.isupper() and isinstance(v, int)}


class Client(Node):
    def __init__(self):
        super().__init__('moveit_pick_and_place', parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, USE_SIM_TIME)])
        self.ac = ActionClient(self, MoveGroup, '/move_action')
        self.grip = self.create_publisher(Float64, '/arm_controller/gripper_command', 10)
        self._ready = False

    def move_to(self, name, xyz):
        return self.move_q(name, kin.ik(*xyz), xyz)

    def move_q(self, name, q, xyz=None):
        goal = MoveGroup.Goal()
        req = MotionPlanRequest()
        req.group_name = 'arm'
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.25
        req.max_acceleration_scaling_factor = 0.25
        # Joint-space goal from the Lab 3 closed-form IK, which keeps the gripper pointing down
        # (a position-only KDL goal lets joint4 land anywhere, and the fingers then miss the object).
        cons = Constraints()
        for jn, qv in zip(('joint1', 'joint2', 'joint3', 'joint4'), q):
            cons.joint_constraints.append(JointConstraint(joint_name=jn, position=float(qv),
                                          tolerance_above=0.002, tolerance_below=0.002, weight=1.0))
        req.goal_constraints = [cons]
        goal.request = req
        goal.planning_options = PlanningOptions(plan_only=False)
        self.get_logger().info('%s: planning and executing to %s' % (name, xyz if xyz else 'joints %s deg' % [round(math.degrees(v)) for v in q]))
        self.ac.wait_for_server()
        if not self._ready:
            time.sleep(0.5)
            self._ready = True
        for _ in range(3):
            fut = self.ac.send_goal_async(goal)
            rclpy.spin_until_future_complete(self, fut, timeout_sec=3.0)
            if fut.done():
                break
        handle = fut.result()
        if not handle.accepted:
            self.get_logger().error('%s: goal rejected' % name); return False
        res_fut = handle.get_result_async()
        rclpy.spin_until_future_complete(self, res_fut)
        code = res_fut.result().result.error_code.val
        self.get_logger().info('%s: %s' % (name, CODES.get(code, code)))
        return code == MoveItErrorCodes.SUCCESS

    def gripper(self, closed):
        self.grip.publish(Float64(data=1.0 if closed else 0.0))
        self.get_logger().info('gripper %s' % ('closed' if closed else 'open'))
        end = self.get_clock().now().nanoseconds + 2_500_000_000     # let the fingers finish moving
        while self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)


def main():
    rclpy.init()
    c = Client()
    def up(p):
        """Via point: straight above the target if reachable, else further out along the radius."""
        r, ang = math.hypot(p[0], p[1]), math.atan2(p[1], p[0])
        for cand in ((p[0], p[1], p[2] + HOVER), ((r + HOVER) * math.cos(ang), (r + HOVER) * math.sin(ang), p[2])):
            try:
                kin.ik(*cand); return cand
            except kin.IKError:
                continue
        return p
    # The upper arm sweeps through the vertical plane of the pick pose on its way up, and the cube and its
    # stand are in that plane. MoveIt does not know about them, so the plan turns joint1 aside first.
    q_pick = kin.ik(*PICK)
    q_via = kin.ik(*up(PICK))
    q1 = q_pick[0] + SWING
    steps = [('turn aside', lambda: c.move_q('turn aside', (q1, 0.0, 0.0, 0.0))),
             ('raise arm beside the pick', lambda: c.move_q('raise arm beside the pick', (q1,) + tuple(q_via[1:]))),
             ('approach pick', lambda: c.move_to('approach pick', up(PICK))),
             ('open gripper', lambda: c.gripper(False) or True),
             ('move to pick', lambda: c.move_to('move to pick', PICK)),
             ('grip', lambda: c.gripper(True) or True),
             ('lift out', lambda: c.move_to('lift out', up(PICK))),
             ('approach drop', lambda: c.move_to('approach drop', up(DROP))),
             ('move to drop', lambda: c.move_to('move to drop', DROP)),
             ('release', lambda: c.gripper(False) or True)]
    for name, step in steps:
        if not step():
            c.get_logger().error('stopped at: %s' % name); sys.exit(1)
    c.get_logger().info('pick and place finished')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
