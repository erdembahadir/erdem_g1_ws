#!/usr/bin/env python3
"""Move one Dex3 hand through the bridge's <side>_hand_controller (needs the bridge started with hands_enabled:=true, state ACTIVE).
Usage: g1_hand.py left|right STATE                    STATE: open | close | grasp | pinch | point  (either argument order)
       g1_hand.py left|right --joint index_0 --deg -30    ONE finger joint to an ABSOLUTE angle (short or full joint name), the others stay
       g1_hand.py left|right --set "index_0=-0.5,thumb_2=0.8"   several joints, ABSOLUTE radians, the others stay
open/close are the SRDF named states; grasp = every finger joint at its URDF limit in the closing direction (thumb_1 as in `close`);
pinch = thumb and index towards each other, middle/ring open (APPROXIMATE, tune with --set); point = index open, the other fingers closed.
Every target is clamped to the URDF limits. One trajectory from the current finger positions, at most 0.25 rad/s, at least 2 s.
Ctrl-C cancels: the bridge holds the hand where it is. Asks y/N before sending (--plan-only: show and stop)."""
import argparse, math, sys, time
import xml.etree.ElementTree as ET
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from control_msgs.action import FollowJointTrajectory
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectoryPoint
from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray

MAX_RATE = 0.25   # rad/s
MIN_TIME = 2.0

LEFT_STATES = {   # absolute targets for the LEFT hand in rad (right = mirrored: sign flipped, clamped to the right limits); only the listed joints
    "pinch": {"thumb_1": 0.5, "thumb_2": 0.9, "index_0": -0.55, "index_1": -0.7},
    "point": {"index_0": 0.0, "index_1": 0.0, "middle_0": "limit", "middle_1": "limit", "thumb_1": 0.163, "thumb_2": 0.873},
}
FINGERS = ("index_0", "index_1", "middle_0", "middle_1")


def urdf_limits():
    root = ET.parse(get_package_share_directory("g1_description") + "/urdf/g1_29dof_with_hand.urdf").getroot()
    return {j.get("name"): (float(j.find("limit").get("lower")), float(j.find("limit").get("upper")))
            for j in root.findall("joint") if "_hand_" in j.get("name", "") and j.find("limit") is not None}


def full_name(side, j):
    return j if j.startswith(side + "_hand_") else f"{side}_hand_{j.removeprefix('hand_').removesuffix('_joint')}_joint"


def state_targets(side, name, lim, cur):
    """absolute target for the joints a named state sets (open/close: the whole SRDF group state)"""
    if name in ("open", "close"):
        return named_state(side, name)
    closing = lambda j: lim[j][0] if lim[j][0] < -0.5 else lim[j][1]   # fingers close towards their non-zero limit
    if name == "grasp":
        t = {full_name(side, f): closing(full_name(side, f)) for f in FINGERS}
        t[full_name(side, "thumb_2")] = closing(full_name(side, "thumb_2"))
        t[full_name(side, "thumb_1")] = named_state(side, "close")[full_name(side, "thumb_1")]
        return t
    if name in LEFT_STATES:
        sign = 1.0 if side == "left" else -1.0
        t = {}
        for j, v in LEFT_STATES[name].items():
            f = full_name(side, j)
            t[f] = closing(f) if v == "limit" else sign * v
        return t
    raise SystemExit(f"unknown state {name} (open, close, grasp, pinch, point)")


def named_state(side, name):
    srdf = ET.parse(get_package_share_directory("g1_moveit_config") + "/config/g1.srdf").getroot()
    for gs in srdf.findall("group_state"):
        if gs.get("group") == f"{side}_hand" and gs.get("name") == name:
            return {j.get("name"): float(j.get("value")) for j in gs.findall("joint")}
    raise SystemExit(f"no SRDF state {name} for group {side}_hand")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("words", nargs="*", help="left|right and, for a named state, open|close|grasp|pinch|point")
    ap.add_argument("--joint"); ap.add_argument("--deg", type=float); ap.add_argument("--set", dest="setp")
    ap.add_argument("--plan-only", action="store_true"); ap.add_argument("--yes", action="store_true", help="skip the y/N (tests only)")
    a = ap.parse_args()
    sides = [w for w in a.words if w in ("left", "right")]
    names = [w for w in a.words if w not in ("left", "right")]
    if len(sides) != 1 or len(names) > 1 or (len(names) + (a.joint is not None) + (a.setp is not None)) != 1 or (a.joint is None) != (a.deg is None):
        raise SystemExit(__doc__)
    side = sides[0]
    lim = urdf_limits()
    hand = [j for j in lim if j.startswith(side + "_hand_")]
    want = {}
    if names:
        want = state_targets(side, names[0], lim, None)
        label = names[0]
    elif a.joint:
        want = {full_name(side, a.joint): math.radians(a.deg)}; label = f"{a.joint} {a.deg:g} deg"
    else:
        for item in a.setp.split(","):
            k, v = item.split("="); want[full_name(side, k.strip())] = float(v)
        label = "set"
    for j in want:
        if j not in hand:
            raise SystemExit(f"unknown joint {j}; the {side} hand has: {', '.join(sorted(hand))}")
    for j in list(want):
        c = min(max(want[j], lim[j][0]), lim[j][1])
        if abs(c - want[j]) > 1e-9:
            print(f"  {j}: {want[j]:+.3f} is outside the URDF limits [{lim[j][0]:+.3f}, {lim[j][1]:+.3f}]: clamped to {c:+.3f}")
        want[j] = c
    rclpy.init()
    node = rclpy.create_node("g1_hand")
    joints, state = {}, {}
    node.create_subscription(JointState, "/joint_states", lambda m: joints.update(zip(m.name, m.position)), 10)
    def diag(m):
        for st in m.status:
            state.update({kv.key: kv.value for kv in st.values})
    node.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", diag, 10)
    end = time.time() + 10
    while (not set(hand) <= set(joints) or "state" not in state) and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not set(hand) <= set(joints) or "state" not in state:
        raise SystemExit("REJECTED: no /joint_states or no bridge diagnostics (bridge not running or the link is down)")
    cur = {n: joints[n] for n in sorted(hand)}
    goal_q = {n: want.get(n, cur[n]) for n in cur}   # joints the command does not mention stay where they are
    delta = {n: goal_q[n] - cur[n] for n in goal_q}
    t = max(MIN_TIME, max(abs(d) for d in delta.values()) / MAX_RATE)
    print(f"{side} hand: {label}, bridge state {state['state']}, {t:.1f} s")
    for n in goal_q:
        print(f"    {n:30s} {cur[n]:+.3f} -> {goal_q[n]:+.3f} rad" + ("" if n in want else "   (stays)"))
    if a.plan_only:
        return
    if state["state"] != "ACTIVE":
        raise SystemExit(f"REJECTED: bridge state is {state['state']}, not ACTIVE")
    if not a.yes and input("Send to the hand? [y/N] ").strip().lower() != "y":
        raise SystemExit("not confirmed, nothing sent")
    client = ActionClient(node, FollowJointTrajectory, f"/{side}_hand_controller/follow_joint_trajectory")
    if not client.wait_for_server(timeout_sec=5):
        raise SystemExit(f"REJECTED: no /{side}_hand_controller action server (is the bridge started with hands_enabled:=true?)")
    g = FollowJointTrajectory.Goal()
    g.trajectory.joint_names = list(goal_q)
    for sec, q in ((0.0, cur), (t, goal_q)):
        p = JointTrajectoryPoint(positions=[q[n] for n in goal_q], velocities=[0.0] * len(goal_q))
        p.time_from_start = Duration(sec=int(sec), nanosec=int((sec % 1) * 1e9))
        g.trajectory.points.append(p)
    fut = client.send_goal_async(g)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10)
    h = fut.result()
    if h is None or not h.accepted:
        raise SystemExit("REJECTED by the bridge (see its log: state not ACTIVE, start tolerance, heartbeat)")
    res = h.get_result_async()
    print("  moving ... (Ctrl-C cancels)", flush=True)
    try:
        while not res.done():
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        h.cancel_goal_async(); time.sleep(0.5); raise SystemExit("cancelled: the bridge holds the hand where it is")
    code = res.result().result.error_code
    end = time.time() + 0.6
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.05)
    errs = {n: abs(joints[n] - goal_q[n]) for n in goal_q}
    worst = max(errs, key=errs.get)
    print(("DONE" if code == 0 else f"FINISHED with error code {code}") + f": max error to the target {errs[worst]:.3f} rad ({worst})")

if __name__ == "__main__":
    main()
