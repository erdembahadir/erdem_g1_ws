#!/usr/bin/env python3
"""First-motion helper (5d): move ONE arm joint by a few degrees and back through the bridge's FollowJointTrajectory server (the bridge's
checks and velocity cap apply; the bridge must be engaged). Publishes no command topic.
Usage: g1_single_joint_move.py [--joint left_elbow_joint] [--deg 3] [--seconds 3] [--stay]      (|deg| <= 10; asks before moving)
--stay: do not move back (e.g. shoulder_roll outward when MoveIt reports a hand-hip start collision: left +, right -)."""
import argparse, math, sys, time
import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory as FJT
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

ap = argparse.ArgumentParser()
ap.add_argument("--joint", default="left_elbow_joint")
ap.add_argument("--deg", type=float, default=3.0)
ap.add_argument("--seconds", type=float, default=3.0)
ap.add_argument("--stay", action="store_true")
ap.add_argument("--yes", action="store_true", help="no prompt (simulator tests)")
a = ap.parse_args()
side = a.joint.split("_")[0]
names = [f"{side}_{j}_joint" for j in "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()]
if a.joint not in names or abs(a.deg) > 10 or a.seconds < 1:
    sys.exit("need an arm joint, |deg| <= 10 and seconds >= 1")
rclpy.init()
n = rclpy.create_node("g1_single_joint_move")
js = {}
n.create_subscription(JointState, "/joint_states", lambda m: js.update(zip(m.name, m.position)), 10)
client = ActionClient(n, FJT, f"/{side}_arm_controller/follow_joint_trajectory")
end = time.time() + 10
while (not js or not client.server_is_ready()) and time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.1)
if not js or not client.server_is_ready():
    sys.exit("no /joint_states or no action server")


def move(target, label):
    rclpy.spin_once(n, timeout_sec=0.2)
    start = [js[j] for j in names]
    goal = FJT.Goal()
    goal.trajectory.joint_names = names
    for t, q in ((0.0, start), (a.seconds, target)):
        p = JointTrajectoryPoint(positions=q)
        p.time_from_start.sec, p.time_from_start.nanosec = int(t), int((t % 1) * 1e9)
        goal.trajectory.points.append(p)
    f = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    h = f.result()
    if h is None or not h.accepted:
        sys.exit(f"{label}: goal rejected (engaged? see the bridge log)")
    r = h.get_result_async()
    rclpy.spin_until_future_complete(n, r, timeout_sec=a.seconds + 20)
    end = time.time() + 0.5
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.05)
    res = r.result().result
    i = names.index(a.joint)
    print(f"{label}: result {res.error_code} '{res.error_string}'; {a.joint} commanded {math.degrees(target[i]):.2f} deg, measured {math.degrees(js[a.joint]):.2f} deg")


q0 = [js[j] for j in names]
q1 = list(q0)
q1[names.index(a.joint)] += math.radians(a.deg)
print(f"{a.joint}: now {math.degrees(js[a.joint]):.2f} deg, will move by {a.deg:+.1f} deg over {a.seconds:.1f} s" + ("" if a.stay else " and back"))
if not a.yes and input("Continue? [y/N] ").strip().lower() != "y":
    sys.exit("aborted")
move(q1, "out")
if a.stay:
    sys.exit(0)
if not a.yes and input("Move back? [Y/n] ").strip().lower() == "n":
    sys.exit(0)
move(q0, "back")
