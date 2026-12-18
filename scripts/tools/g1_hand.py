#!/usr/bin/env python3
"""Open or close one Dex3 hand through the bridge's <side>_hand_controller (needs the hands enabled in the bridge, state ACTIVE).
Usage: g1_hand.py open|close left|right [--plan-only]
The target is the SRDF named state `open` / `close` of the group <side>_hand. One trajectory from the current finger positions, slow
(the bridge caps every joint at 0.5 rad/s; this uses at most 0.25 rad/s, at least 2 s). Ctrl-C cancels: the bridge holds the hand where it is.
Asks y/N before sending."""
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

def named_state(side, name):
    srdf = ET.parse(get_package_share_directory("g1_moveit_config") + "/config/g1.srdf").getroot()
    for gs in srdf.findall("group_state"):
        if gs.get("group") == f"{side}_hand" and gs.get("name") == name:
            return {j.get("name"): float(j.get("value")) for j in gs.findall("joint")}
    raise SystemExit(f"no SRDF state {name} for group {side}_hand")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("what", choices=["open", "close"]); ap.add_argument("side", choices=["left", "right"])
    ap.add_argument("--plan-only", action="store_true"); ap.add_argument("--yes", action="store_true", help="skip the y/N (tests only)")
    a = ap.parse_args()
    goal_q = named_state(a.side, a.what)
    rclpy.init()
    node = rclpy.create_node("g1_hand")
    joints, state = {}, {}
    node.create_subscription(JointState, "/joint_states", lambda m: joints.update(zip(m.name, m.position)), 10)
    def diag(m):
        for st in m.status:
            state.update({kv.key: kv.value for kv in st.values})
    node.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", diag, 10)
    end = time.time() + 10
    while (not set(goal_q) <= set(joints) or "state" not in state) and time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if not set(goal_q) <= set(joints) or "state" not in state:
        raise SystemExit("REJECTED: no /joint_states or no bridge diagnostics (bridge not running or the link is down)")
    cur = {n: joints[n] for n in goal_q}
    delta = {n: goal_q[n] - cur[n] for n in goal_q}
    t = max(MIN_TIME, max(abs(d) for d in delta.values()) / MAX_RATE)
    print(f"{a.side} hand: {a.what}, bridge state {state['state']}, {t:.1f} s")
    for n in goal_q:
        print(f"    {n:30s} {cur[n]:+.3f} -> {goal_q[n]:+.3f} rad")
    if a.plan_only:
        return
    if state["state"] != "ACTIVE":
        raise SystemExit(f"REJECTED: bridge state is {state['state']}, not ACTIVE")
    if not a.yes and input("Send to the hand? [y/N] ").strip().lower() != "y":
        raise SystemExit("not confirmed, nothing sent")
    client = ActionClient(node, FollowJointTrajectory, f"/{a.side}_hand_controller/follow_joint_trajectory")
    if not client.wait_for_server(timeout_sec=5):
        raise SystemExit(f"REJECTED: no /{a.side}_hand_controller action server (is the bridge started with hands_enabled:=true?)")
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
    err = max(abs(joints[n] - goal_q[n]) for n in goal_q)
    print(("DONE" if code == 0 else f"FINISHED with error code {code}") + f": max error to the {a.what} state {err:.3f} rad")

if __name__ == "__main__":
    main()
