#!/usr/bin/env python3
"""--arms-only: skip the hand parts and the pose-error pass limit becomes 80 mm (arm_sdk / real lowcmd profile: no gravity compensation, measured 40-65 mm sag).
Headless MoveIt 2 test for the G1 arms (mock hardware demo must be running: ros2 launch g1_moveit_config demo.launch.py use_rviz:=false).
(i) /compute_ik per arm, (ii) plan+execute home -> ready -> home for both_arms, (iii) plan+execute Cartesian pose goals per arm."""
import sys, time, copy
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.srv import GetPositionIK, GetPositionFK, GetStateValidity
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (Constraints, JointConstraint, PositionConstraint, OrientationConstraint,
                             MotionPlanRequest, PlanningOptions, RobotState, BoundingVolume, MoveItErrorCodes)
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

SRDF = get_package_share_directory("g1_moveit_config") + "/config/g1.srdf"
TIP = {"left_arm": "left_hand_palm_link", "right_arm": "right_hand_palm_link"}
CODES = {v: k for k, v in MoveItErrorCodes.__dict__.items() if k.isupper() and isinstance(v, int)}


def named_state(group, name):
    for gs in ET.parse(SRDF).getroot().iter("group_state"):
        if gs.get("group") == group and gs.get("name") == name:
            return {j.get("name"): float(j.get("value")) for j in gs.iter("joint")}
    raise KeyError((group, name))


class T(Node):
    def __init__(self):
        super().__init__("g1_moveit_test")
        self.ik = self.create_client(GetPositionIK, "/compute_ik")
        self.fk = self.create_client(GetPositionFK, "/compute_fk")
        self.mg = ActionClient(self, MoveGroup, "/move_action")
        self.valid = self.create_client(GetStateValidity, "/check_state_validity")
        self.js = None
        self.create_subscription(JointState, "/joint_states", lambda m: setattr(self, "js", m), 10)

    def wait(self):
        for c in (self.ik, self.fk, self.valid):
            assert c.wait_for_service(timeout_sec=30), f"{c.srv_name} not available"
        assert self.mg.wait_for_server(timeout_sec=30), "/move_action not available"
        t0 = time.time()
        while self.js is None and time.time() - t0 < 10:
            rclpy.spin_once(self, timeout_sec=0.1)

    def call(self, client, req):
        f = client.call_async(req); rclpy.spin_until_future_complete(self, f, timeout_sec=20); return f.result()

    def fk_pose(self, group, joints):
        r = GetPositionFK.Request(); r.header.frame_id = "world"; r.fk_link_names = [TIP[group]]
        r.robot_state.joint_state.name = list(joints); r.robot_state.joint_state.position = list(joints.values())
        res = self.call(self.fk, r); return res.pose_stamped[0]

    def ik_solve(self, group, pose, seed, avoid=True):
        r = GetPositionIK.Request(); q = r.ik_request
        q.group_name = group; q.ik_link_name = TIP[group]; q.pose_stamped = pose; q.avoid_collisions = avoid
        q.timeout.sec = 0; q.timeout.nanosec = 200_000_000
        q.robot_state.joint_state.name = list(seed); q.robot_state.joint_state.position = list(seed.values())
        t0 = time.time(); res = self.call(self.ik, r)
        return res, time.time() - t0

    def is_valid(self, joints, group):
        r = GetStateValidity.Request(); r.group_name = group
        r.robot_state.joint_state.name = list(joints); r.robot_state.joint_state.position = list(joints.values())
        res = self.call(self.valid, r); return res.valid, [(c.contact_body_1, c.contact_body_2) for c in res.contacts]

    def go(self, group, goal_constraints, label, execute=True, quiet=False):
        req = MotionPlanRequest(); req.group_name = group; req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0; req.max_velocity_scaling_factor = 0.3; req.max_acceleration_scaling_factor = 0.3
        req.planner_id = "RRTConnectkConfigDefault" if False else ""
        req.goal_constraints = [goal_constraints]
        goal = MoveGroup.Goal(); goal.request = req
        goal.planning_options = PlanningOptions(); goal.planning_options.plan_only = not execute
        t0 = time.time()
        gf = self.mg.send_goal_async(goal); rclpy.spin_until_future_complete(self, gf, timeout_sec=20)
        h = gf.result(); rf = h.get_result_async(); rclpy.spin_until_future_complete(self, rf, timeout_sec=90)
        res = rf.result().result; wall = time.time() - t0
        ok = res.error_code.val == MoveItErrorCodes.SUCCESS
        n = len(res.planned_trajectory.joint_trajectory.points)
        dur = res.planned_trajectory.joint_trajectory.points[-1].time_from_start if n else None
        if quiet: return ok
        print(f"  [{'PASS' if ok else 'FAIL'}] {label}: {CODES.get(res.error_code.val, res.error_code.val)}  planning_time={res.planning_time:.3f}s "
              f"wall(plan+exec)={wall:.2f}s waypoints={n} traj_duration={(dur.sec + dur.nanosec*1e-9) if dur else 0:.2f}s", flush=True)
        return ok

    @staticmethod
    def joint_goal(vals):
        c = Constraints()
        for n, v in vals.items():
            jc = JointConstraint(); jc.joint_name = n; jc.position = float(v); jc.tolerance_above = 1e-3; jc.tolerance_below = 1e-3; jc.weight = 1.0
            c.joint_constraints.append(jc)
        return c

    @staticmethod
    def pose_goal(group, ps):
        c = Constraints(); pc = PositionConstraint(); pc.header = ps.header; pc.link_name = TIP[group]
        sp = SolidPrimitive(); sp.type = SolidPrimitive.SPHERE; sp.dimensions = [0.005]
        bv = BoundingVolume(); bv.primitives = [sp]; bv.primitive_poses = [ps.pose]; pc.constraint_region = bv; pc.weight = 1.0
        oc = OrientationConstraint(); oc.header = ps.header; oc.link_name = TIP[group]; oc.orientation = ps.pose.orientation
        oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = 0.02; oc.weight = 1.0
        c.position_constraints = [pc]; c.orientation_constraints = [oc]; return c


ARMS_ONLY = "--arms-only" in sys.argv


def main():
    rclpy.init(); t = T(); t.wait(); fails = 0
    cur = dict(zip(t.js.name, t.js.position))
    print("joint_states joints:", len(cur))
    home = {g: named_state(g, "home") for g in ("left_arm", "right_arm", "both_arms")}
    ready = {g: named_state(g, "ready") for g in ("left_arm", "right_arm", "both_arms")}
    print("== (i) /compute_ik, one reachable pose per arm (target = FK of a perturbed 'ready' state, seed = current home)")
    targets = {}
    for g in ("left_arm", "right_arm"):
        q = dict(ready[g]); sgn = 1 if g.startswith("left") else -1
        k = [j for j in q if j.endswith("shoulder_yaw_joint")][0]; q[k] += 0.2 * sgn
        k = [j for j in q if j.endswith("elbow_joint")][0]; q[k] += 0.3
        ps = t.fk_pose(g, q); targets[g] = ps
        seed = dict(cur); res, dt = t.ik_solve(g, ps, seed)
        ok = res.error_code.val == MoveItErrorCodes.SUCCESS
        names = res.solution.joint_state.name
        sol = dict(zip(names, res.solution.joint_state.position))
        moved = [n for n in sol if n in seed and abs(sol[n] - seed[n]) > 1e-6]
        print(f"  [{'PASS' if ok else 'FAIL'}] IK {g}: {CODES.get(res.error_code.val)} in {dt*1000:.0f} ms; target xyz=({ps.pose.position.x:.3f},{ps.pose.position.y:.3f},{ps.pose.position.z:.3f}) frame={ps.header.frame_id}; "
              f"joints changed by IK: {len(moved)} -> {[m.replace('_joint','') for m in moved]}")
        fails += not ok
        bad = copy.deepcopy(ps); bad.pose.position.x = 0.0; bad.pose.position.y = 0.0; bad.pose.position.z = 0.05   # inside the torso/pelvis
        res2, _ = t.ik_solve(g, bad, dict(cur)); ok2 = res2.error_code.val != MoveItErrorCodes.SUCCESS
        print(f"  [{'PASS' if ok2 else 'FAIL'}] negative control {g}: pose inside the torso -> {CODES.get(res2.error_code.val)} (must NOT succeed with collision checking on)")
        fails += not ok2
        res3, _ = t.ik_solve(g, bad, dict(cur), avoid=False); ok3 = res3.error_code.val == MoveItErrorCodes.SUCCESS
        print(f"  [{'PASS' if ok3 else 'FAIL'}] same pose with avoid_collisions=false -> {CODES.get(res3.error_code.val)} (proves the previous failure was collision, not reachability)")
        fails += not ok3
    print("== plan-only timing (5 runs each, wall time of the MoveGroup request, no execution)")
    for lbl, g, c in [("both_arms home->ready", "both_arms", t.joint_goal(ready["both_arms"])), ("left_arm pose goal", "left_arm", t.pose_goal("left_arm", targets["left_arm"])),
                      ("right_arm pose goal", "right_arm", t.pose_goal("right_arm", targets["right_arm"]))]:
        ts = []
        for _ in range(5):
            t0 = time.time(); ok = t.go(g, c, lbl, execute=False, quiet=True); ts.append(time.time() - t0); fails += not ok
        print(f"  {lbl}: min {min(ts)*1000:.0f} ms  mean {sum(ts)/len(ts)*1000:.0f} ms  max {max(ts)*1000:.0f} ms")
    print("== (ii) plan + execute both_arms home -> ready -> home")
    fails += not t.go("both_arms", t.joint_goal(home["both_arms"]), "both_arms -> home (start)")
    fails += not t.go("both_arms", t.joint_goal(ready["both_arms"]), "both_arms home -> ready")
    fails += not t.go("both_arms", t.joint_goal(home["both_arms"]), "both_arms ready -> home")
    print("== (iii) Cartesian pose goals (plan + execute), start from home")
    LIM = 0.08 if ARMS_ONLY else 0.01
    for g in ("left_arm", "right_arm"):
        fails += not t.go(g, t.pose_goal(g, targets[g]), f"{g} pose goal")
        time.sleep(0.5); rclpy.spin_once(t, timeout_sec=0.2)
        now = dict(zip(t.js.name, t.js.position)); got = t.fk_pose(g, now).pose.position; want = targets[g].pose.position
        e = ((got.x-want.x)**2 + (got.y-want.y)**2 + (got.z-want.z)**2) ** 0.5
        print(f"     achieved tip position error after execution: {e*1000:.2f} mm ({'PASS' if e < LIM else 'FAIL'}, limit {LIM*1000:.0f} mm)"); fails += not (e < LIM)
    if not ARMS_ONLY:
        print("== (iv) hand groups: open -> close -> open (plan + execute)")
        hopen = {g: named_state(g, "open") for g in ("left_hand", "right_hand")}
        hclose = {g: named_state(g, "close") for g in ("left_hand", "right_hand")}
        for g in ("left_hand", "right_hand"):
            fails += not t.go(g, t.joint_goal(hclose[g]), f"{g} open -> close")
            time.sleep(0.4); rclpy.spin_once(t, timeout_sec=0.2)
            now = dict(zip(t.js.name, t.js.position)); e = max(abs(now[j] - v) for j, v in hclose[g].items())
            print(f"     max |joint error| vs close after execution: {e:.4f} rad ({'PASS' if e < 0.02 else 'FAIL'}; 0.02 rad: simulated Dex3 joint friction leaves ~0.01 rad, mock hardware is exact)"); fails += not (e < 0.02)
            fails += not t.go(g, t.joint_goal(hopen[g]), f"{g} close -> open")
        ts = []
        for g in ("left_hand", "right_hand"):
            for _ in range(5):
                t0 = time.time(); ok = t.go(g, t.joint_goal(hclose[g]), g, execute=False, quiet=True); ts.append(time.time() - t0); fails += not ok
        print(f"  hand plan-only wall time (10 runs): min {min(ts)*1000:.0f} ms  mean {sum(ts)/len(ts)*1000:.0f} ms  max {max(ts)*1000:.0f} ms")
        print("== (v) state validity of named-state combinations (arms x hands, full self-collision check)")
        full = dict(zip(t.js.name, t.js.position))
        for an in ("home", "ready"):
            for hn, hs in (("open", hopen), ("close", hclose)):
                q = dict(full); q.update(home["both_arms"] if an == "home" else ready["both_arms"]); q.update(hs["left_hand"]); q.update(hs["right_hand"])
                ok, cts = t.is_valid(q, "both_arms"); print(f"  [{'PASS' if ok else 'FAIL'}] arms {an} + hands {hn}: valid={ok} {cts[:3]}"); fails += not ok
    print("== return to home")
    fails += not t.go("both_arms", t.joint_goal(home["both_arms"]), "both_arms -> home (end)")
    time.sleep(0.5)
    fin = dict(zip(t.js.name, t.js.position)); err = max(abs(fin[j] - v) for j, v in home["both_arms"].items())
    print(f"final max |joint error| vs home: {err:.4f} rad")
    print("RESULT:", "ALL PASS" if fails == 0 else f"{fails} FAILED")
    rclpy.shutdown(); sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
