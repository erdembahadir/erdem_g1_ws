#!/usr/bin/env python3
"""Safety-rule checks for g1_arm_bridge (sim running, bridge running, no other lowcmd publisher):
1) a trajectory whose first point is 0.3 rad away from the current state is rejected; 2) a goal can be canceled mid-way and the joints then hold;
3) targets beyond the URDF limits are clamped (left thumb_0 asked for 3.0 rad, limit 1.047); 4) a malformed goal (unknown joint) is rejected."""
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory as FJT
from trajectory_msgs.msg import JointTrajectoryPoint
from unitree_hg.msg import HandCmd

class T(Node):
    def __init__(self):
        super().__init__("bridge_safety_test"); self.js = None; self.hq = None
        self.create_subscription(JointState, "/joint_states", lambda m: setattr(self, "js", dict(zip(m.name, m.position))), 10)
        self.create_subscription(HandCmd, "/dex3/left/cmd", lambda m: setattr(self, "hq", [c.q for c in m.motor_cmd]), 10)
        self.hmax = -9.0
        self.create_subscription(HandCmd, "/dex3/left/cmd", lambda m: setattr(self, "hmax", max(self.hmax, m.motor_cmd[0].q)), 10)
    def spin(self, s):
        t = time.time() + s
        while time.time() < t: rclpy.spin_once(self, timeout_sec=0.02)

def goal(names, pts):
    g = FJT.Goal(); g.trajectory.joint_names = names
    for t, q in pts:
        p = JointTrajectoryPoint(); p.positions = list(q); p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9)); g.trajectory.points.append(p)
    return g

def main():
    rclpy.init(); n = T(); ok = True
    def chk(c, m):
        nonlocal ok; ok = ok and c; print(f"  [{'PASS' if c else 'FAIL'}] {m}", flush=True)
    while n.js is None: n.spin(0.1)
    arm = ["left_shoulder_pitch_joint", "left_shoulder_roll_joint", "left_shoulder_yaw_joint", "left_elbow_joint", "left_wrist_roll_joint", "left_wrist_pitch_joint", "left_wrist_yaw_joint"]
    ac = ActionClient(n, FJT, "/left_arm_controller/follow_joint_trajectory"); assert ac.wait_for_server(10)
    cur = [n.js[j] for j in arm]
    # 1) bad start point
    bad = list(cur); bad[3] += 0.3
    f = ac.send_goal_async(goal(arm, [(0.0, bad), (1.0, bad)])); rclpy.spin_until_future_complete(n, f, timeout_sec=5)
    chk(not f.result().accepted, "first point 0.3 rad from the current state -> rejected")
    # 4) unknown joint
    f = ac.send_goal_async(goal(["left_elbow_joint", "right_elbow_joint"], [(0.0, [cur[3], 0.0]), (1.0, [cur[3], 0.0])])); rclpy.spin_until_future_complete(n, f, timeout_sec=5)
    chk(not f.result().accepted, "joint that belongs to another controller -> rejected")
    # 2) cancel mid-way
    d = 0.8 if cur[3] < 0.3 else -0.8   # move away from the nearest joint limit
    tgt = list(cur); tgt[3] = cur[3] + d
    f = ac.send_goal_async(goal(arm, [(0.0, cur), (2.0, tgt)])); rclpy.spin_until_future_complete(n, f, timeout_sec=5); gh = f.result()
    chk(gh.accepted, "valid 2 s trajectory accepted"); n.spin(1.0)
    c = gh.cancel_goal_async(); rclpy.spin_until_future_complete(n, c, timeout_sec=5); n.spin(0.5)
    e1 = n.js[arm[3]]; n.spin(1.5); e2 = n.js[arm[3]]
    mv = (e1 - cur[3]) * (1 if d > 0 else -1)
    chk(0.2 < mv < 0.7 and abs(e2 - e1) < 0.01, f"canceled after ~1 s of a 2 s move: elbow moved {e1-cur[3]:+.3f} rad toward the target ({d:+.1f} rad) but did not complete it, then holds (drift over next 1.5 s {abs(e2-e1):.4f} rad)")
    # 3) clamp
    hc = ActionClient(n, FJT, "/left_hand_controller/follow_joint_trajectory"); assert hc.wait_for_server(10)
    hn = ["left_hand_thumb_%d_joint" % k for k in range(3)] + ["left_hand_middle_0_joint", "left_hand_middle_1_joint", "left_hand_index_0_joint", "left_hand_index_1_joint"]
    h0 = [n.js[j] for j in hn]; h1 = list(h0); h1[0] = 3.0
    n.hmax = -9.0
    f = hc.send_goal_async(goal(hn, [(0.0, h0), (2.0, h1)])); rclpy.spin_until_future_complete(n, f, timeout_sec=5); gh = f.result()
    r = gh.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=15)
    chk(n.hmax <= 1.0472 + 1e-6 and n.hmax > 1.0, f"thumb_0 target 3.0 rad -> max commanded q on /dex3/left/cmd = {n.hmax:.4f} (URDF limit 1.0472); goal result error_code {r.result().result.error_code}")
    # restore
    h1[0] = h0[0]; f = hc.send_goal_async(goal(hn, [(0.0, [n.js[j] for j in hn]), (1.5, h0)])); rclpy.spin_until_future_complete(n, f, timeout_sec=5); n.spin(2.0)
    print("RESULT:", "ALL PASS" if ok else "FAILED"); rclpy.shutdown(); sys.exit(0 if ok else 1)
main()
