#!/usr/bin/env python3
"""Steady-state hold test (sim + sim.launch.py running). Moves both_arms to the SRDF named states 'home' then 'ready' through MoveIt,
waits for the arms to settle, then records /joint_states for <seconds> (default 10) and reports, per arm joint, mean(q) - commanded value,
plus the waist and leg deviation from the bridge's hold reference (/g1_arm_bridge/hold_q)."""
import sys, time
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import JointState
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, PlanningOptions, MoveItErrorCodes

SRDF = get_package_share_directory("g1_moveit_config") + "/config/g1.srdf"

def named(group, name):
    for gs in ET.parse(SRDF).getroot().iter("group_state"):
        if gs.get("group") == group and gs.get("name") == name:
            return {j.get("name"): float(j.get("value")) for j in gs.iter("joint")}

class N(Node):
    def __init__(self):
        super().__init__("g1_hold_test"); self.q = None; self.hold = None; self.rec = None
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(JointState, "/g1_arm_bridge/hold_q", lambda m: setattr(self, "hold", dict(zip(m.name, m.position))),
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.mg = ActionClient(self, MoveGroup, "/move_action"); self.gc = None
        self.create_subscription(JointState, "/g1_arm_bridge/gravity_check", self.on_gc, 10)
    def on_gc(self, m):
        if self.gc is not None: self.gc.append((dict(zip(m.name, m.position)), dict(zip(m.name, m.velocity)), dict(zip(m.name, m.effort))))
    def on_js(self, m):
        self.q = dict(zip(m.name, m.position))
        if self.rec is not None: self.rec.append(self.q)
    def spin(self, s):
        t = time.time() + s
        while time.time() < t: rclpy.spin_once(self, timeout_sec=0.01)
    def go(self, vals):
        req = MotionPlanRequest(); req.group_name = "both_arms"; req.num_planning_attempts = 5; req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.5; req.max_acceleration_scaling_factor = 0.5
        c = Constraints()
        for j, v in vals.items():
            jc = JointConstraint(); jc.joint_name = j; jc.position = v; jc.tolerance_above = jc.tolerance_below = 1e-3; jc.weight = 1.0; c.joint_constraints.append(jc)
        req.goal_constraints = [c]; g = MoveGroup.Goal(); g.request = req; g.planning_options = PlanningOptions(); g.planning_options.plan_only = False
        f = self.mg.send_goal_async(g); rclpy.spin_until_future_complete(self, f, timeout_sec=20)
        r = f.result().get_result_async(); rclpy.spin_until_future_complete(self, r, timeout_sec=60)
        return r.result().result.error_code.val == MoveItErrorCodes.SUCCESS

def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    rclpy.init(); n = N()
    while n.q is None or n.hold is None: n.spin(0.1)
    assert n.mg.wait_for_server(30)
    for st in ("home", "ready"):
        vals = named("both_arms", st)
        ok = n.go(vals); n.spin(3.0)
        n.rec = []; n.gc = []; n.spin(dur); rec = n.rec; gcs = n.gc; n.rec = None; n.gc = None
        arm = sorted(vals)
        err = {j: float(np.mean([r[j] for r in rec]) - vals[j]) for j in arm}
        wob = {j: float(np.max([abs(r[j] - n.hold[j]) for r in rec])) for j in n.hold}
        mean_dev = {j: float(np.mean([r[j] for r in rec]) - n.hold[j]) for j in ("waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint")}
        short = lambda j: j.replace("_joint", "").replace("left_", "L_").replace("right_", "R_").replace("shoulder", "sh").replace("wrist", "wr")
        print(f"HOLD {st}: reached={ok} samples={len(rec)}")
        print("  steady-state error per arm joint [rad]: " + ", ".join(f"{short(j)} {e:+.4f}" for j, e in err.items()))
        print(f"  max |error| over arm joints {max(abs(e) for e in err.values()):.4f} rad; mean |error| {np.mean([abs(e) for e in err.values()]):.4f} rad")
        if gcs:
            joints = [j for j in gcs[0][0]]
            mod = {j: float(np.mean([g[0][j] for g in gcs])) for j in joints}; app = {j: float(np.mean([g[1][j] for g in gcs])) for j in joints}; ff = {j: float(np.mean([g[2][j] for g in gcs])) for j in joints}
            sig = [j for j in joints if max(abs(mod[j]), abs(app[j] - ff[j])) > 0.3]
            # load the actuators carry = applied - nothing else: at rest applied torque == load. With comp ON, applied = ff + kp*err, so model vs applied is the full check
            agree = [j for j in sig if mod[j] * app[j] > 0]
            print("  model tau_g vs applied torque [Nm] (waist+arms, |value|>0.3): " + ", ".join(f"{short(j)} {mod[j]:+.2f}/{app[j]:+.2f}" for j in sig))
            print(f"  sign agreement {len(agree)}/{len(sig)}; ff torque applied (gravity comp) mean |tau_ff| arms {np.mean([abs(ff[j]) for j in joints if 'waist' not in j]):.2f} Nm")
        print(f"  waist_pitch mean offset from hold {mean_dev['waist_pitch_joint']:+.4f} rad; waist roll {mean_dev['waist_roll_joint']:+.4f}; waist yaw {mean_dev['waist_yaw_joint']:+.4f}; max leg deviation {max(v for k, v in wob.items() if 'waist' not in k):.4f} rad", flush=True)
    rclpy.shutdown()
main()
