# Lab 3: DH parameters and inverse kinematics

## 1. Arm geometry

Dimensions are those of the Lab 3 brief (Figure 1 and the link table): base 71 mm, L1 100 mm, L2 128 mm, L3 70 mm, end effector 110 mm (joint4 to the fingertips). `arm.urdf` uses the same numbers, so the kinematics match what Gazebo simulates. The Lab 2 package structure, topics and launch file are unchanged. All lengths are constants at the top of `kinematics.py`.

- joint1 turns about the vertical Z axis (yaw).
- joint2, joint3 and joint4 turn about horizontal axes parallel to Y (pitch). L2, L3 and the gripper therefore always lie in one vertical plane, and positive pitch tilts a link downward, as in `arm.urdf`.
- The shoulder (joint2 axis) is at height h0 = 71 + 100 = 171 mm above the working plane.
- Every joint is limited to +/- 90 degrees, as in the Lab 2 URDF. These limits were not widened.

At q = (0, 0, 0, 0) the arm is stretched out along +X: tip at (308, 0, 171) mm.

## 2. DH parameters

Standard (distal) convention. Frame 0 sits on the working plane at the base axis. Frame i is reached from frame i-1 by `Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i)`.

| Joint i | a_i (mm) | alpha_i | d_i (mm) | theta_i |
|---|---|---|---|---|
| 1 | 0 | +90 deg | 171 | q1 |
| 2 | 128 (L2) | 0 | 0 | -q2 |
| 3 | 70 (L3) | 0 | 0 | -q3 |
| 4 | 110 (end effector) | 0 | 0 | -q4 |

The alpha of +90 degrees turns z1 into the horizontal axis -Y. A rotation about -Y by theta is a rotation about +Y by -theta, which is why theta_i = -q_i for the three pitch joints: the URDF joints rotate about +Y.

Forward kinematics is the product

T = T01 T12 T23 T34, with T(i-1,i) = Rz(theta_i) Tz(d_i) Tx(a_i) Rx(alpha_i).

The last row already ends at the gripper tip, so no separate T4E is needed. The tip position is the last column of T. `kinematics.fk` multiplies these matrices numerically. Unit tests compare it with the planar closed form

r = L2 cos(q2) + L3 cos(q2+q3) + Lg cos(q2+q3+q4)
z = h0 - L2 sin(q2) - L3 sin(q2+q3) - Lg sin(q2+q3+q4)
(x, y) = (r cos q1, r sin q1)

and the two agree to 1e-12 m on 500 random poses. The zero pose gives (308, 0, 171) mm as expected.

## 3. Inverse kinematics (analytical)

The goal gives only a position (x, y, z), but the arm has four joints, so one degree of freedom is left over. I use it as the tool pitch phi = q2 + q3 + q4 (the gripper's tilt below horizontal).

1. **Base angle.** q1 = atan2(y, x). The target must not lie on the base axis, where q1 is undefined.
2. **Wrist centre.** Step back from the tip along the gripper: rw = r - Lg cos(phi), zw = z + Lg sin(phi) - h0, with r = sqrt(x^2 + y^2).
3. **Reachability.** Let D = sqrt(rw^2 + zw^2). The two-link chain L2, L3 reaches the wrist centre only if |L2 - L3| <= D <= L2 + L3. Otherwise there is no solution for this phi.
4. **Elbow.** By the law of cosines, cos(q3) = (D^2 - L2^2 - L3^2) / (2 L2 L3), so q3 = +/- acos(...). The positive root is the elbow-up configuration and is preferred.
5. **Shoulder.** q2 = -( atan2(zw, rw) + atan2(L3 sin q3, L2 + L3 cos q3) ).
6. **Wrist.** q4 = phi - q2 - q3.

The solver first tries phi = 90 degrees (gripper pointing straight down, natural for picking). If that violates a joint limit or is out of reach, it tilts the gripper in 1 degree steps, alternating both directions, until a solution inside all limits exists.

**Unreachable targets and singularities.** The goal is rejected (`IKError`) when the target is farther than L2 + L3 + Lg from the shoulder, below the working plane, on the base axis, or when no tool pitch gives a solution inside the joint limits. A wrist centre within 1 mm of D = L2 + L3 is treated as the stretched-arm singularity and also rejected. The action server solves both the pick and the drop pose before moving, so an unreachable drop pose aborts the goal with `success=False` before the arm picks anything up.

**Check.** IK(FK(q)) returns a configuration whose FK equals the original position to 1e-9 m (500 random poses, `tests/test_kinematics.py`). Different joint angles can give the same tip position, because phi is free, so the check is on position, not on matching angles. With phi fixed, the original angles are recovered.

**Workspace note.** The brief's example command uses pick (0.1, 0, 0.2) m and drop (0.2, 0.1, 0.05) m. With the brief's link lengths and the +/-90 degree limits both are reachable, so the limits stay as they are. The pick pose is near the top of the workspace: IK finds a tool pitch of 81 degrees (gripper tilted 9 degrees from vertical) with q = (0, -83.9, 75.4, 89.5) degrees, and q4 is 0.5 degrees from its limit. The drop pose gives q = (26.6, -2.1, 18.3, 58.8) degrees. There is no room above the pick pose (the wrist would have to be fully stretched), so the approach point is the same height, 60 mm further out along the radius, and the gripper moves in from the side.

## 4. Arrival detection

During a move the server runs `fk` on the latest `/joint_states` and compares the tip with the target. The distance in millimetres is published as feedback every 100 ms. The phase ends when the distance is 3 mm or less (parameter `tolerance_mm`).

## 5. Gripper

The two prismatic fingers are described in `arm.urdf`. The server publishes a `std_msgs/Float64` on `/arm_controller/gripper_command` (0 = open, 1 = closed), `gripper_adapter` maps it to the Gazebo finger controllers, and the server waits until the finger position stops changing. The kinematic tip is the fingertip: the end effector is 80 mm of body plus 30 mm of fingers, 110 mm in total as in the brief.
