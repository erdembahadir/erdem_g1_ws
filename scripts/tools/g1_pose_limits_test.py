#!/usr/bin/env python3
"""Offline test of g1_pose_goal.py's first-run limits (no ROS graph, nothing moves): hand-made plans through check_and_show.
    python3 scripts/tools/g1_pose_limits_test.py          inside any g1 shell"""
import argparse, os, sys
from moveit_msgs.msg import RobotTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import g1_pose_goal as P

geo, fails = P.Geometry(), []


def case(label, side, roll_from, roll_to, expect, unsafe=False, via=None):
    """shoulder roll outward angle [rad] from -> (via) -> to, elbow straight enough that the hand passes the hip"""
    names, sign = P.arm_joints(side), 1 if side == "left" else -1
    q = lambda r: [0.0, sign * r, 0.0, 1.2, 0.0, 0.0, 0.0]
    tool = P.Tool.__new__(P.Tool)
    tool.a, tool.geo, tool.diag, tool.side, tool.names = argparse.Namespace(unsafe_limits=unsafe), geo, {}, side, names
    tool.joints = dict(zip(names, q(roll_from)))
    t = RobotTrajectory()
    t.joint_trajectory.joint_names = names
    for r in [roll_from] + ([via] if via is not None else []) + [roll_to]:
        t.joint_trajectory.points.append(JointTrajectoryPoint(positions=q(r)))
    try:
        tool.check_and_show(t, label)
        got = "accepted"
    except P.Rejected as e:
        got = str(e)
    ok = expect in got
    print(f"  [{'PASS' if ok else 'FAIL'}] {side} {label}: {got[:120]}")
    if not ok:
        fails.append(label)


for side in ("left", "right"):
    case("outward move", side, 0.6, 0.8, "accepted")
    case("goal near the hip", side, 0.55, 0.15, "goal puts")
    case("path passes near the hip", side, 0.55, 0.55, "path brings", via=0.15)
    case("joint over 0.5 rad", side, 0.6, 1.2, "moves 0.600 rad")
    case("same goal with --unsafe-limits", side, 0.55, 0.15, "accepted", unsafe=True)
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
