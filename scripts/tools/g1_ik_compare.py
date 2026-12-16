#!/usr/bin/env python3
"""IK solver comparison through MoveIt's /compute_ik: the same small palm steps, KDL against the solver in kinematics.yaml.
Starts its own move_group on DDS domain 45 (lo): no bridge, no simulator, nothing that could move. About 3 minutes.
Per posture and arm: 1 / 2 / 3 cm along +-x, +-y, +-z and 5 / 10 deg about +-x, +-y, +-z, each seeded with the posture, plus marker-drag
sequences (1 cm increments, each seeded with the previous solution, as RViz does). A flip is a joint change > 0.5 rad for one such step.
Inside a g1 SIM shell:   python3 scripts/tools/g1_ik_compare.py [--only kdl|config] [--repeats 3] [--details]"""
import argparse, os, signal, subprocess, sys, tempfile, time
os.environ["ROS_DOMAIN_ID"] = "45"
import numpy as np
import pinocchio as pin
import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from g1_pose_goal import Geometry, READY, arm_joints, rotation_angle

assert os.environ.get("G1_MODE") == "sim", "simulator shell only"
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--only", choices=["kdl", "config"])
ap.add_argument("--repeats", type=int, default=3)
ap.add_argument("--details", action="store_true")
ap.add_argument("--set", action="append", default=[], metavar="KEY=VALUE", help="override a pick_ik parameter of both arms (tuning)")
a = ap.parse_args()

KDL = "".join(f"""{s}_arm:
  kinematics_solver: kdl_kinematics_plugin/KDLKinematicsPlugin
  kinematics_solver_search_resolution: 0.005
  kinematics_solver_timeout: 0.05
""" for s in ("left", "right"))
LAUNCH = '''
import os
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
def generate_launch_description():
    b = MoveItConfigsBuilder("g1", package_name="g1_moveit_config").planning_pipelines(pipelines=["ompl"])
    if os.environ["G1_IK_YAML"]:
        b = b.robot_description_kinematics(file_path=os.environ["G1_IK_YAML"])
    return LaunchDescription([Node(package="moveit_ros_move_group", executable="move_group", output="log", parameters=[b.to_moveit_configs().to_dict()])])
'''
POSTURES = {   # ARM order, rad
    "ready": READY,
    # resting pose measured on the real robot 2026-12-14 (first row of 20261214_191056_record.csv), left wrist roll clamped to its limit
    "arms-down": {"left": [0.018, 0.109, -0.066, 1.514, -1.972, 0.039, 0.053], "right": [0.069, -0.170, 0.907, 1.520, 1.955, -0.104, -0.332]},
}
AXES = [s * np.eye(3)[i] for i in range(3) for s in (1, -1)]
geo = Geometry()


def steps():
    for cm in (1, 2, 3):
        for ax in AXES:
            yield ax * cm / 100.0, np.zeros(3)
    for deg in (5, 10):
        for ax in AXES:
            yield np.zeros(3), ax * np.radians(deg)


def solve(node, client, side, goal, seed):
    r = GetPositionIK.Request()
    q = r.ik_request
    q.group_name, q.ik_link_name, q.avoid_collisions = f"{side}_arm", f"{side}_hand_palm_link", False   # the solver alone
    ps = PoseStamped()
    ps.header.frame_id = "pelvis"
    ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = map(float, goal.translation)
    ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = map(float, pin.Quaternion(goal.rotation).coeffs())
    q.pose_stamped = ps
    q.timeout.nanosec = 50_000_000
    q.robot_state.joint_state.name, q.robot_state.joint_state.position = list(seed), [float(v) for v in seed.values()]
    f = client.call_async(r)
    rclpy.spin_until_future_complete(node, f, timeout_sec=20)
    res = f.result()
    if res is None or res.error_code.val != 1:
        return None
    sol = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
    return {n: sol[n] for n in arm_joints(side)}


def measure(node, client):
    out = {}
    for posture, per_side in POSTURES.items():
        s = out[posture] = {"n": 0, "solved": 0, "change": [], "flips": 0, "pos": [], "rot": [], "drag_n": 0, "drag_solved": 0, "drag_flips": 0, "drag_change": []}
        for _ in range(a.repeats):
            for side in ("left", "right"):
                names = arm_joints(side)
                start = dict(zip(names, per_side[side]))
                p0 = geo.pose(start, f"{side}_hand_palm_link")
                for dp, dr in steps():
                    goal = p0.copy()
                    goal.translation = p0.translation + dp
                    goal.rotation = pin.exp3(dr) @ p0.rotation
                    s["n"] += 1
                    sol = solve(node, client, side, goal, start)
                    if sol is None:
                        continue
                    d = {n: abs(sol[n] - start[n]) for n in names}
                    worst = max(d, key=d.get)
                    got = geo.pose(sol, f"{side}_hand_palm_link")
                    s["solved"] += 1
                    s["change"].append(d[worst])
                    s["pos"].append(np.linalg.norm(got.translation - goal.translation) * 1000)
                    s["rot"].append(np.degrees(rotation_angle(got.rotation, goal.rotation)))
                    s["flips"] += d[worst] > 0.5
                    if a.details:
                        what = f"{np.round(dp * 100).astype(int)} cm" if dp.any() else f"{np.round(np.degrees(dr)).astype(int)} deg"
                        print(f"    {posture:9s} {side:5s} {what:14s} max change {d[worst]:.3f} rad ({worst}){'   FLIP' if d[worst] > 0.5 else ''}")
                for ax in AXES:   # drag: 8 x 1 cm along one axis
                    seed = dict(start)
                    for k in range(1, 9):
                        goal = p0.copy()
                        goal.translation = p0.translation + ax * k / 100.0
                        s["drag_n"] += 1
                        sol = solve(node, client, side, goal, seed)
                        if sol is None:
                            continue   # the marker does not move; the next increment starts from the same seed
                        d = max(abs(sol[n] - seed[n]) for n in names)
                        s["drag_solved"] += 1
                        s["drag_change"].append(d)
                        s["drag_flips"] += d > 0.5
                        seed = sol
    return out


def report(label, out):
    print(f"== {label}")
    for posture, s in out.items():
        c, g = s["change"] or [float("nan")], s["drag_change"] or [float("nan")]
        print(f"  {posture:9s} steps: solved {s['solved']:3d}/{s['n']}  max joint change median {np.median(c):.3f}  p95 {np.percentile(c, 95):.3f}  worst {max(c):.3f} rad  flips {s['flips']}"
              f"   palm error max {max(s['pos'] or [0]):.1f} mm, {max(s['rot'] or [0]):.1f} deg")
        print(f"  {posture:9s} drag:  solved {s['drag_solved']:3d}/{s['drag_n']}  per increment     median {np.median(g):.3f}  p95 {np.percentile(g, 95):.3f}  worst {max(g):.3f} rad  flips {s['drag_flips']}", flush=True)


def run(label, yaml_path):
    with tempfile.NamedTemporaryFile("w", suffix=".launch.py", delete=False) as f:
        f.write(LAUNCH)
    p = subprocess.Popen(["ros2", "launch", f.name], env=dict(os.environ, G1_IK_YAML=yaml_path), stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("g1_ik_compare")
    client = node.create_client(GetPositionIK, "/compute_ik")
    try:
        if not client.wait_for_service(timeout_sec=60):
            sys.exit(f"{label}: move_group did not come up")
        if yaml_path == "":
            for kv in a.set:
                k, v = kv.split("=")
                for side in ("left", "right"):
                    subprocess.run(["ros2", "param", "set", "/move_group", f"robot_description_kinematics.{side}_arm.{k}", v], check=True, stdout=subprocess.DEVNULL, timeout=30)
        report(label, measure(node, client))
    finally:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.shutdown()
        os.unlink(f.name)


if a.only != "config":
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as y:
        y.write(KDL)
    try:
        run("KDL (previous config)", y.name)
    finally:
        os.unlink(y.name)
if a.only != "kdl":
    run("kinematics.yaml" + "".join(f"  {x}" for x in a.set), "")
