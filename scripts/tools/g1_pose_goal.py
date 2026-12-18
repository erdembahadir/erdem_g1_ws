#!/usr/bin/env python3
"""Move ONE arm's palm to a pose: plan, show, ask, then execute exactly the plan shown. Laptop side, with real.launch.py running and the
bridge engaged. Publishes no command topic: execution goes through move_group to the bridge.

  g1_pose_goal.py --arm left  --dxyz 0 0 5                 palm 5 cm up (cm, pelvis axes: x forward, y left, z up)
  g1_pose_goal.py --arm right --drpy 0 10 0                rotate the palm 10 deg about the pelvis y axis, position unchanged
  g1_pose_goal.py --arm left  --xyz 0.25 0.2 0.1 [--rpy 0 0 0]   absolute (metres; rpy in DEGREES; without --rpy the orientation is kept).
                                           A target further than one call allows: one step toward it, then "run the same command again".
                                           An unreachable target, or one too close to the body, is refused before the first step.
  g1_pose_goal.py --arm left  --print-current   where the palm is now, in --frame (default pelvis). Reads /joint_states only, moves nothing.
  g1_pose_goal.py --arm left  --ready      one step toward the bent-elbow working posture, within the limits below; repeat until it says so.
                                           (From a hanging, straight arm a few cm of palm motion needs a large elbow motion: start here.)
  options: --frame pelvis|torso_link   --repeat-back   --plan-only   --unsafe-limits

Ctrl-C during a motion cancels it (the bridge holds the arm where the command is). Exit: 0 done, 1 refused / rejected / failed."""
import argparse, math, os, signal, sys, termios, time

import coal  # noqa: F401  (pinocchio needs it for mesh distances)
import numpy as np
import pinocchio as pin
import rclpy
from rclpy.action import ActionClient
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import MotionPlanRequest, MoveItErrorCodes, PlanningOptions
from sensor_msgs.msg import JointState

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from g1_moveit_test import CODES, T

# first-run limits (--unsafe-limits turns the rejection into a warning)
MAX_TRANSLATION = 0.10                 # m, palm, from the current pose (also for absolute goals)
MAX_ROTATION = math.radians(20.0)      # rad
MAX_JOINT = 0.5                        # rad, any joint, anywhere along the plan
MIN_CLEARANCE = 0.05                   # m, hand (palm + fingers) to torso / pelvis / waist / head / legs
SCALING = 0.1                          # MoveIt velocity and acceleration scaling
READY = {"left": [0.0, 0.45, 0.0, 0.3, 0.0, 0.0, 0.0], "right": [0.0, -0.45, 0.0, 0.3, 0.0, 0.0, 0.0]}   # ARM order, rad
CORRECT_ABOVE, MAX_CORRECTIONS, MAX_CORRECTION_ERR = 0.005, 3, 0.03   # --xyz closed loop: re-aim when the miss is > 5 mm, at most 3 times, only for misses <= 3 cm
TARGET_DONE = (0.01, math.radians(3.0))   # --xyz: a last step that ends this close to the target is reported as reached
READY_DONE = 0.15                      # rad: without gravity compensation the arm settles about 0.1 rad short of the command
ARM = ["shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw"]
BODY = ("pelvis", "waist", "torso", "head", "logo", "hip", "knee", "ankle")


def arm_joints(side):
    return [f"{side}_{j}_joint" for j in ARM]


class Geometry:
    """FK and hand-to-body distance from the same URDF MoveIt uses."""

    def __init__(self):
        share = get_package_share_directory("g1_description")
        urdf = share + "/urdf/g1_29dof_with_hand.urdf"
        self.model = pin.buildModelFromUrdf(urdf)
        self.data = self.model.createData()
        self.geom = pin.buildGeomFromUrdf(self.model, urdf, pin.GeometryType.COLLISION, package_dirs=[os.path.dirname(share)])
        names = [g.name for g in self.geom.geometryObjects]
        body = [i for i, n in enumerate(names) if any(k in n for k in BODY)]
        self.pairs = {}
        for side in ("left", "right"):
            gm = self.geom.copy()
            gm.removeAllCollisionPairs()
            for h in (i for i, n in enumerate(names) if n.startswith(side + "_hand_")):
                for b in body:
                    gm.addCollisionPair(pin.CollisionPair(h, b))
            self.pairs[side] = (gm, pin.GeometryData(gm))

    def q(self, joints):
        q = pin.neutral(self.model)
        for n, v in joints.items():
            if self.model.existJointName(n):
                q[self.model.joints[self.model.getJointId(n)].idx_q] = v
        return q

    def reach(self, joints, side, goal, frame, tries=80):
        """Can the palm get to `goal` at all? Multi-start least-squares IK, independent of MoveIt's solver (which only looks near its seed).
        None: no solution inside the joint limits. Otherwise the largest hand-to-body clearance [m] among the solutions found."""
        m, d = self.model, self.data
        fid, base = m.getFrameId(f"{side}_hand_palm_link"), m.getFrameId(frame)
        ids = [m.joints[m.getJointId(n)] for n in arm_joints(side)]
        iq, iv = [j.idx_q for j in ids], [j.idx_v for j in ids]
        lo, hi = m.lowerPositionLimit[iq], m.upperPositionLimit[iq]
        q = self.q(joints)
        pin.framesForwardKinematics(m, d, q)
        target = d.oMf[base] * goal
        rng = np.random.default_rng(0)
        best, found = None, 0
        for k in range(tries):
            if k:
                q[iq] = rng.uniform(lo, hi)
            for _ in range(150):
                pin.framesForwardKinematics(m, d, q)
                err = pin.log6(d.oMf[fid].actInv(target)).vector
                if np.linalg.norm(err[:3]) < 1e-3 and np.linalg.norm(err[3:]) < 1e-2:
                    sol = dict(joints, **dict(zip(arm_joints(side), q[iq])))
                    c = self.clearance(sol, side)[0]
                    best, found = c if best is None else max(best, c), found + 1
                    break
                J = pin.computeFrameJacobian(m, d, q, fid, pin.LOCAL)[:, iv]
                step = J.T @ np.linalg.solve(J @ J.T + 1e-4 * np.eye(6), err)
                q[iq] = np.clip(q[iq] + step / max(1.0, np.abs(step).max() / 0.3), lo, hi)
            if best is not None and (best >= MIN_CLEARANCE or found >= 12):
                break
        return best

    def pose(self, joints, link, frame="pelvis"):
        pin.framesForwardKinematics(self.model, self.data, self.q(joints))
        return self.data.oMf[self.model.getFrameId(frame)].actInv(self.data.oMf[self.model.getFrameId(link)]).copy()

    def clearance(self, joints, side):
        """(distance [m], hand geometry, body geometry) of the closest pair; <= 0 means contact."""
        gm, gd = self.pairs[side]
        pin.computeDistances(self.model, self.data, gm, gd, self.q(joints))
        k = min(range(len(gm.collisionPairs)), key=lambda i: gd.distanceResults[i].min_distance)
        p = gm.collisionPairs[k]
        return gd.distanceResults[k].min_distance, gm.geometryObjects[p.first].name[:-2], gm.geometryObjects[p.second].name[:-2]


def fmt_pose(m):
    r = np.degrees(pin.rpy.matrixToRpy(m.rotation))
    return f"xyz ({m.translation[0]:+.3f}, {m.translation[1]:+.3f}, {m.translation[2]:+.3f}) m  rpy ({r[0]:+.1f}, {r[1]:+.1f}, {r[2]:+.1f}) deg"


def rotation_angle(a, b):
    return math.acos(max(-1.0, min(1.0, (np.trace(a.T @ b) - 1.0) / 2.0)))


class Rejected(Exception):
    pass


class Tool:
    def __init__(self, a):
        self.a = a
        self.geo = Geometry()
        self.node = T()
        self.node.wait()
        self.joints, self.joints_t, self.diag, self.watch = {}, 0.0, {}, None
        self.node.create_subscription(type(self.node.js), "/joint_states", self.on_joints, 10)
        self.node.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics",
                                      lambda m: self.diag.update({v.key: v.value for v in m.status[0].values}), 10)
        self.execute_client = ActionClient(self.node, ExecuteTrajectory, "/execute_trajectory")
        self.execute_client.wait_for_server(10)
        end = time.time() + 10
        while (not self.joints or not self.diag) and time.time() < end:
            self.spin(0.1)
        if not self.joints or not self.diag:
            raise Rejected("no /joint_states or no bridge diagnostics: is the bridge running and the link up?")
        self.side = a.arm
        self.names = arm_joints(a.arm)
        self.link = f"{a.arm}_hand_palm_link"

    def on_joints(self, m):
        self.joints.update(zip(m.name, m.position))
        self.joints_t = time.time()
        if self.watch is not None:
            for n, v in zip(m.name, m.position):
                if n in self.watch[0]:
                    self.watch[1][n] = max(self.watch[1].get(n, 0.0), abs(v - self.watch[0][n]))

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait(self, future, seconds):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        if not future.done():
            raise Rejected("no answer from move_group")
        return future.result()

    # -------------------------------------------------------------- goal
    def goal_pose(self, current):
        a = self.a
        goal = current.copy()
        if a.xyz is not None:
            goal.translation = np.array(a.xyz)
            if a.rpy is not None:
                goal.rotation = pin.rpy.rpyToMatrix(*np.radians(a.rpy))
        else:
            if a.dxyz is not None:
                goal.translation = current.translation + np.array(a.dxyz) / 100.0
            if a.drpy is not None:
                goal.rotation = pin.rpy.rpyToMatrix(*np.radians(a.drpy)) @ current.rotation
        return goal

    def limit(self, bad, message):
        if not bad:
            return
        if not self.a.unsafe_limits:
            raise Rejected(message + "  (override: --unsafe-limits)")
        print(f"  WARNING, limit overridden (--unsafe-limits): {message}")

    def solve_ik(self, goal, start):
        """IK for `goal`, near the current joints. The solver caps how far one solve may go from its seed: a larger move is solved in
        increments, each seeded with the previous solution. The plan to the result is still checked as a whole (MAX_JOINT)."""
        try:
            return self.solve_near(goal, start)
        except Rejected:
            current = self.geo.pose(start, self.link, self.a.frame)
            n = math.ceil(max(np.linalg.norm(goal.translation - current.translation) / 0.025, rotation_angle(current.rotation, goal.rotation) / math.radians(5.0)))
            if n < 2:
                raise
            rot, seed = pin.log3(current.rotation.T @ goal.rotation), dict(start)
            for k in range(1, n + 1):
                via = pin.SE3(current.rotation @ pin.exp3(k / n * rot), current.translation + k / n * (goal.translation - current.translation))
                solution = self.solve_near(via, seed)
                seed.update(solution)
            return solution

    def solve_near(self, goal, start):
        """Several seeded IK calls (collision aware); keep the solution closest to the seed."""
        ps = PoseStamped()
        ps.header.frame_id = self.a.frame
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in goal.translation)
        quat = pin.Quaternion(goal.rotation)
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = (float(v) for v in quat.coeffs())
        best, code = None, None
        rng = np.random.default_rng(0)
        for k in range(12):
            seed = dict(start)
            if k:
                for n in self.names:
                    seed[n] += float(rng.uniform(-0.15, 0.15))
            res, _ = self.node.ik_solve(f"{self.side}_arm", ps, seed)
            code = res.error_code.val
            if code != MoveItErrorCodes.SUCCESS:
                continue
            sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
            worst = max(abs(sol[n] - start[n]) for n in self.names)
            if best is None or worst < best[0]:
                best = (worst, {n: sol[n] for n in self.names})
        if best is None:
            raise Rejected(f"no collision-free IK solution for this pose ({CODES.get(code, code)}): unreachable or inside the body")
        return best[1]

    # -------------------------------------------------------------- plan / check / execute
    def plan(self, target):
        req = MotionPlanRequest()
        req.group_name = f"{self.side}_arm"
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = req.max_acceleration_scaling_factor = SCALING
        req.start_state.is_diff = True
        req.goal_constraints = [T.joint_goal(target)]
        g = MoveGroup.Goal(request=req, planning_options=PlanningOptions(plan_only=True))
        h = self.wait(self.node.mg.send_goal_async(g), 20)
        res = self.wait(h.get_result_async(), 30).result
        if res.error_code.val != MoveItErrorCodes.SUCCESS:
            c = self.geo.clearance(self.joints, self.side)
            hint = "" if c[0] > 0.002 else (f"\n  {c[1]} touches {c[2]}: MoveIt cannot plan from a start in contact. Roll the shoulder out first: "
                                            f"g1_single_joint_move.py --joint {self.side}_shoulder_roll_joint --deg {10 if self.side == 'left' else -10} --stay")
            raise Rejected(f"planning failed: {CODES.get(res.error_code.val, res.error_code.val)} (start or goal in collision?){hint}")
        return res.planned_trajectory

    def check_and_show(self, trajectory, label):
        jt = trajectory.joint_trajectory
        if set(jt.joint_names) != set(self.names):
            raise Rejected(f"plan moves other joints than the {self.side} arm: {jt.joint_names}")
        start = dict(self.joints)
        states = [dict(start, **dict(zip(jt.joint_names, p.positions))) for p in jt.points]
        delta = {n: states[-1][n] - start[n] for n in self.names}
        excursion = {n: max(abs(s[n] - start[n]) for s in states) for n in self.names}
        worst = max(excursion, key=excursion.get)
        end = jt.points[-1].time_from_start
        duration = end.sec + end.nanosec * 1e-9
        c_start = self.geo.clearance(start, self.side)
        along = [self.geo.clearance(s, self.side) for s in states[::max(1, len(states) // 40)] + [states[-1]]]
        c_path, c_end = min(along), along[-1]
        print(f"\nPLAN ({label}): {self.side} arm, {len(jt.points)} points, predicted duration {duration:.1f} s (scaling {SCALING})")
        for n in self.names:
            print(f"    {n:28s} {delta[n]:+.3f} rad  ({math.degrees(delta[n]):+6.1f} deg)")
        print(f"  max joint displacement along the plan: {excursion[worst]:.3f} rad ({worst})")
        print(f"  hand clearance to body: now {c_start[0] * 100:.1f} cm, minimum along plan {c_path[0] * 100:.1f} cm, at goal {c_end[0] * 100:.1f} cm ({c_end[1]} - {c_end[2]})")
        sag = max(float(self.diag.get(f"err/{n}", 0.0)) for n in self.names)
        if sag > 0.03:
            print(f"  WARNING: this arm is {sag:.3f} rad off its command (gravity sag). Expect the palm to miss the goal by several cm, "
                  "possibly moving AGAINST the requested direction")
        other = "right" if self.side == "left" else "left"
        print(f"  NOT moving (not in this plan): {other} arm, waist, legs (the bridge holds them)")
        self.limit(excursion[worst] > MAX_JOINT, f"{worst} moves {excursion[worst]:.3f} rad, limit {MAX_JOINT} rad")
        self.limit(c_end[0] < MIN_CLEARANCE, f"goal puts {c_end[1]} {c_end[0] * 100:.1f} cm from {c_end[2]}, limit {MIN_CLEARANCE * 100:.0f} cm")
        floor = min(MIN_CLEARANCE, c_start[0]) - 0.005
        self.limit(c_path[0] < floor, f"path brings {c_path[1]} to {c_path[0] * 100:.1f} cm from {c_path[2]}")

    def confirm(self, question):
        if sys.stdin.isatty():
            termios.tcflush(sys.stdin, termios.TCIFLUSH)   # a key pressed before the plan was shown must not confirm it
        return input(question + " [y/N] ").strip().lower() == "y"

    def ready_to_execute(self):
        self.spin(0.5)
        if self.diag.get("state") != "ACTIVE":
            raise Rejected(f"bridge state is {self.diag.get('state')}, not ACTIVE: check the robot, then "
                           "`ros2 service call /g1_arm_bridge/engage std_srvs/srv/Trigger`")
        if time.time() - self.joints_t > 0.5:
            raise Rejected("/joint_states is stale: link problem")

    def execute(self, trajectory):
        self.ready_to_execute()
        interrupted = []
        old = signal.signal(signal.SIGINT, lambda *_: interrupted.append(True))
        try:
            others = {n: v for n, v in self.joints.items() if n not in self.names and "_hand_" not in n}
            self.watch = (others, {})
            h = self.wait(self.execute_client.send_goal_async(ExecuteTrajectory.Goal(trajectory=trajectory)), 10)
            if not h.accepted:
                raise Rejected("move_group refused the trajectory")
            result, cancelled = h.get_result_async(), False
            print("  executing ... (Ctrl-C cancels)", flush=True)
            while not result.done():
                rclpy.spin_once(self.node, timeout_sec=0.05)
                if interrupted and not cancelled:
                    print("  Ctrl-C: cancelling", flush=True)
                    h.cancel_goal_async()
                    cancelled = True
            self.spin(1.0)
            moved = self.watch[1]
        finally:
            self.watch = None
            signal.signal(signal.SIGINT, old)
        other = "right" if self.side == "left" else "left"
        print(f"  measured max change: {other} arm {max(moved.get(n, 0) for n in arm_joints(other)):.4f} rad, "
              f"waist and legs {max([v for n, v in moved.items() if n not in arm_joints(other)] or [0]):.4f} rad")
        code = result.result().result.error_code.val
        if cancelled:
            raise Rejected("cancelled by the operator; the bridge holds the arm. Check the robot before the next command")
        if self.diag.get("state") != "ACTIVE":
            raise Rejected(f"motion aborted, bridge state {self.diag.get('state')} (LINK_LOST: restore the link; TRACKING_ABORT: check what the arm hit; then ~/engage. STOPPED: remote e-stop, restart the bridge)")
        if code != MoveItErrorCodes.SUCCESS:
            raise Rejected(f"execution failed: {CODES.get(code, code)}")

    def run_ready(self):
        start = dict(self.joints)
        delta = {n: t - start[n] for n, t in zip(self.names, READY[self.side])}
        if max(map(abs, delta.values())) <= READY_DONE:
            print(f"{self.side} arm is at the working posture (within {READY_DONE} rad): nothing to do")
            return
        current = self.geo.pose(start, self.link)
        for percent in range(100, 0, -2):   # the largest part of the way that keeps every limit
            s = percent / 100.0
            target = {n: start[n] + s * d for n, d in delta.items()}
            pose = self.geo.pose(dict(start, **target), self.link)
            if self.a.unsafe_limits or (max(abs(s * d) for d in delta.values()) <= MAX_JOINT - 0.01
                                        and np.linalg.norm(pose.translation - current.translation) <= MAX_TRANSLATION
                                        and rotation_angle(current.rotation, pose.rotation) <= MAX_ROTATION):
                break
        print(f"toward the working posture: {percent} % of the remaining way")
        trajectory = self.plan(target)
        self.check_and_show(trajectory, f"{percent} % toward the working posture")
        if self.a.plan_only:
            return
        if not self.confirm("Send this plan to the robot?"):
            raise Rejected("not confirmed, nothing sent")
        self.execute(trajectory)
        left = max(abs(t - self.joints[n]) for n, t in zip(self.names, READY[self.side]))
        print(f"STEP DONE: {left:.3f} rad from the working posture" + ("" if left <= READY_DONE else ": run the same command again"))

    def step_toward(self, current, target, start):
        """The largest part of the way to `target` that fits the per-call limits and has an IK solution inside the joint limit."""
        dist, angle = float(np.linalg.norm(target.translation - current.translation)), rotation_angle(current.rotation, target.rotation)
        s = min(1.0, (MAX_TRANSLATION - 0.002) / max(dist, 1e-9), (MAX_ROTATION - math.radians(0.5)) / max(angle, 1e-9))
        if dist <= MAX_TRANSLATION and angle <= MAX_ROTATION:
            s = 1.0
        rot = pin.log3(current.rotation.T @ target.rotation)
        why = None
        while s * max(dist / 0.005, angle / math.radians(1.0)) >= 1.0 or s == 1.0:   # down to steps of 5 mm / 1 deg
            goal = pin.SE3(current.rotation @ pin.exp3(s * rot), current.translation + s * (target.translation - current.translation))
            try:
                sol = self.solve_ik(goal, start)
                if max(abs(sol[n] - start[n]) for n in self.names) <= MAX_JOINT - 0.02:
                    return goal, sol, s
                why = f"even a short step needs more than {MAX_JOINT} rad in one joint"
            except Rejected as e:
                why = str(e)
            s *= 0.6
        raise Rejected(f"no step toward the target from here: {why}. Try an intermediate target, or --ready first")

    def run(self):
        a = self.a
        if a.ready:
            return self.run_ready()
        start_arm = {n: self.joints[n] for n in self.names}
        closed_loop = a.xyz is not None and not a.unsafe_limits and not a.plan_only
        target = None
        want = None   # what this pass steps toward: the target, then (correction passes) the target shifted by the last miss
        for attempt in range(1 + (MAX_CORRECTIONS if closed_loop else 0)):
            start_joints = dict(self.joints)
            current = self.geo.pose(start_joints, self.link, a.frame)
            goal = self.goal_pose(current) if attempt == 0 else None
            solution, fraction = None, 1.0
            if a.xyz is not None and not a.unsafe_limits:
                if attempt == 0:
                    target = want = goal
                    print(f"frame: {a.frame}   link: {self.link}\n  target palm:  {fmt_pose(target)}")
                clear = self.geo.reach(start_joints, self.side, want, a.frame)
                if clear is None:
                    raise Rejected("target is unreachable: no arm configuration inside the joint limits puts the palm there with this orientation")
                if clear < MIN_CLEARANCE:
                    raise Rejected(f"target is too close to the body: the best arm configuration found leaves {max(clear, 0.0) * 100:.1f} cm hand clearance, limit {MIN_CLEARANCE * 100:.0f} cm")
                goal, solution, fraction = self.step_toward(current, want, start_joints)
                if fraction < 1.0:
                    print(f"  further than one call allows: this step goes {fraction * 100:.0f} % of the way")
            dist, angle = float(np.linalg.norm(goal.translation - current.translation)), rotation_angle(current.rotation, goal.rotation)
            print(f"frame: {a.frame}   link: {self.link}\n  current palm: {fmt_pose(current)}\n  goal palm:    {fmt_pose(goal)}"
                  f"\n  move: {dist * 100:.1f} cm, {math.degrees(angle):.1f} deg   bridge state: {self.diag.get('state')}, dry_run {self.diag.get('dry_run')}")
            self.limit(dist > MAX_TRANSLATION + 1e-6, f"move of {dist * 100:.1f} cm, limit {MAX_TRANSLATION * 100:.0f} cm")
            self.limit(angle > MAX_ROTATION + 1e-6, f"rotation of {math.degrees(angle):.1f} deg, limit {math.degrees(MAX_ROTATION):.0f} deg")
            trajectory = self.plan(solution if solution is not None else self.solve_ik(goal, start_joints))
            self.check_and_show(trajectory, "to goal" if attempt == 0 else f"correction {attempt}/{MAX_CORRECTIONS}")
            if a.plan_only:
                return
            if not self.confirm("Send this plan to the robot?" if attempt == 0 else f"Send correction {attempt}/{MAX_CORRECTIONS}?"):
                if attempt:
                    print("correction not confirmed: the arm stays where it is")
                    break
                raise Rejected("not confirmed, nothing sent")
            self.execute(trajectory)
            got = self.geo.pose(self.joints, self.link, a.frame)
            step = got.translation - current.translation
            print(f"REACHED: {fmt_pose(got)}\n  error to goal: {np.linalg.norm(got.translation - goal.translation) * 1000:.1f} mm, "
                  f"{math.degrees(rotation_angle(got.rotation, goal.rotation)):.1f} deg; palm moved ({step[0] * 100:+.1f}, {step[1] * 100:+.1f}, {step[2] * 100:+.1f}) cm")
            if target is None:
                break
            d, r = float(np.linalg.norm(got.translation - target.translation)), rotation_angle(got.rotation, target.rotation)
            if fraction == 1.0 and d <= (CORRECT_ABOVE if closed_loop else TARGET_DONE[0]) and (a.rpy is None or r <= TARGET_DONE[1]):
                print("TARGET REACHED" + (f" after {attempt} correction(s)" if attempt else ""))
                break
            if fraction < 1.0 or not closed_loop:
                again = "" if a.rpy is not None else f"   (orientation is kept as it is at each call; to pin it add --rpy {' '.join(f'{v:.1f}' for v in np.degrees(pin.rpy.matrixToRpy(target.rotation)))})"
                print(f"STEP DONE: {d * 100:.1f} cm from the target: run the same command again{again if fraction < 1.0 and r > math.radians(1.0) else ''}")
                break
            if d <= CORRECT_ABOVE:
                print(f"TARGET REACHED within {CORRECT_ABOVE * 1000:.0f} mm ({d * 1000:.1f} mm): no correction needed")
                break
            if attempt and d >= last_d:
                print(f"correction did not improve the error ({last_d * 1000:.1f} -> {d * 1000:.1f} mm): stopping; the arm stays where it is")
                break
            if attempt == MAX_CORRECTIONS or d > MAX_CORRECTION_ERR:
                print(f"STEP DONE: {d * 1000:.1f} mm from the target after {attempt} correction(s)" + ("" if d <= MAX_CORRECTION_ERR else " (too far for an automatic correction)"))
                break
            last_d = d
            want = pin.SE3(target.rotation, target.translation + (target.translation - got.translation))   # re-aim at goal + (goal - reached)
            print(f"  error {d * 1000:.1f} mm > {CORRECT_ABOVE * 1000:.0f} mm: re-aiming at goal + (goal - reached), correction {attempt + 1}/{MAX_CORRECTIONS}")
        if a.repeat_back:
            self.spin(1.0)
            back = self.plan(start_arm)
            self.check_and_show(back, "back to the starting joint pose")
            if not self.confirm("Send the return plan?"):
                raise Rejected("return not confirmed: the arm stays where it is")
            self.execute(back)
            print(f"RETURNED: max joint difference to the start {max(abs(self.joints[n] - start_arm[n]) for n in self.names):.3f} rad")


def print_current(a):
    node = rclpy.create_node("g1_pose_print")
    joints = {}
    node.create_subscription(JointState, "/joint_states", lambda m: joints.update(zip(m.name, m.position)), 10)
    need, end = set(arm_joints(a.arm)), time.time() + 10
    while not need <= set(joints) and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    if not need <= set(joints):
        raise Rejected("no /joint_states: is the bridge running and the link up?")
    m = Geometry().pose(joints, f"{a.arm}_hand_palm_link", a.frame)
    rpy = np.degrees(pin.rpy.matrixToRpy(m.rotation))
    print(f"frame: {a.frame} (x forward, y left, z up)   link: {a.arm}_hand_palm_link\n  current palm: {fmt_pose(m)}")
    print(f"  as a target:  --arm {a.arm} --xyz {' '.join(f'{v:.3f}' for v in m.translation)}      with this orientation: --rpy {' '.join(f'{v:.1f}' for v in rpy)}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--arm", required=True, choices=["left", "right"])
    ap.add_argument("--xyz", nargs=3, type=float, metavar=("X", "Y", "Z"), help="absolute palm position, m")
    ap.add_argument("--rpy", nargs=3, type=float, metavar=("R", "P", "Y"), help="absolute orientation, DEG (with --xyz)")
    ap.add_argument("--dxyz", nargs=3, type=float, metavar=("DX", "DY", "DZ"), help="relative, CM, in --frame axes")
    ap.add_argument("--drpy", nargs=3, type=float, metavar=("DR", "DP", "DY"), help="relative rotation, DEG, about --frame axes")
    ap.add_argument("--ready", action="store_true", help="one limited step toward the working posture")
    ap.add_argument("--print-current", action="store_true", help="print the palm pose in --frame and exit; moves nothing")
    ap.add_argument("--frame", default="pelvis", choices=["pelvis", "torso_link"])
    ap.add_argument("--repeat-back", action="store_true")
    ap.add_argument("--plan-only", action="store_true")
    ap.add_argument("--unsafe-limits", action="store_true")
    a = ap.parse_args()
    absolute, relative = a.xyz is not None or a.rpy is not None, a.dxyz is not None or a.drpy is not None
    if (absolute + relative + a.ready + a.print_current) != 1 or (a.rpy is not None and a.xyz is None) or ((a.ready or a.print_current) and a.repeat_back):
        ap.error("give exactly one of --xyz [--rpy], --dxyz / --drpy, --ready, --print-current")
    if not all(math.isfinite(v) for g in (a.xyz, a.rpy, a.dxyz, a.drpy) if g for v in g):
        ap.error("goal values must be finite numbers")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl-C is ours: it has to cancel a running motion
    code = 0
    try:
        print_current(a) if a.print_current else Tool(a).run()
    except Rejected as e:
        print(f"REJECTED: {e}")
        code = 1
    except (KeyboardInterrupt, EOFError):
        print("\ninterrupted, nothing sent")
        code = 1
    rclpy.try_shutdown()
    sys.exit(code)


if __name__ == "__main__":
    main()
