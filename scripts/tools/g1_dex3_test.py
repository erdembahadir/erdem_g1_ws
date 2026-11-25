#!/usr/bin/env python3
"""Dex3-in-sim test (sim_hands:=dex3, simulator + sim.launch.py running).
For each hand: MoveIt open -> close -> open on left_hand/right_hand, while recording /dex3/<side>/cmd and /lf/dex3/<side>/state.
Reports state rate, max |state q - cmd q| during the motion, settle time after the command stops, final error vs the SRDF named state."""
import sys, time
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, PlanningOptions, MoveItErrorCodes
from unitree_hg.msg import HandCmd, HandState

SRDF = get_package_share_directory("g1_moveit_config") + "/config/g1.srdf"
DEX3 = ["thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1"]

def named(group, name):
    for gs in ET.parse(SRDF).getroot().iter("group_state"):
        if gs.get("group") == group and gs.get("name") == name:
            return {j.get("name"): float(j.get("value")) for j in gs.iter("joint")}

class N(Node):
    def __init__(self):
        super().__init__("g1_dex3_test")
        self.cmd = {"left": [], "right": []}; self.st = {"left": [], "right": []}; self.rec = False
        for s in ("left", "right"):
            self.create_subscription(HandCmd, f"/dex3/{s}/cmd", lambda m, s=s: self.on_cmd(s, m), 10)
            self.create_subscription(HandState, f"/lf/dex3/{s}/state", lambda m, s=s: self.on_st(s, m), 10)
        self.mg = ActionClient(self, MoveGroup, "/move_action")
    def on_cmd(self, s, m):
        if self.rec: self.cmd[s].append((time.time(), [c.q for c in m.motor_cmd]))
    def on_st(self, s, m):
        if self.rec: self.st[s].append((time.time(), [x.q for x in m.motor_state], [x.tau_est for x in m.motor_state]))
    def spin(self, t):
        e = time.time() + t
        while time.time() < e: rclpy.spin_once(self, timeout_sec=0.01)
    def go(self, group, vals):
        req = MotionPlanRequest(); req.group_name = group; req.num_planning_attempts = 5; req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = 0.5; req.max_acceleration_scaling_factor = 0.5
        c = Constraints()
        for j, v in vals.items():
            jc = JointConstraint(); jc.joint_name = j; jc.position = v; jc.tolerance_above = jc.tolerance_below = 1e-3; jc.weight = 1.0; c.joint_constraints.append(jc)
        req.goal_constraints = [c]; g = MoveGroup.Goal(); g.request = req; g.planning_options = PlanningOptions(); g.planning_options.plan_only = False
        f = self.mg.send_goal_async(g); rclpy.spin_until_future_complete(self, f, timeout_sec=20)
        r = f.result().get_result_async(); rclpy.spin_until_future_complete(self, r, timeout_sec=60)
        return r.result().result.error_code.val == MoveItErrorCodes.SUCCESS

def analyse(n, side, t0, label, expect):
    cmd = n.cmd[side]; st = n.st[side]
    ct = np.array([c[0] for c in cmd]); cq = np.array([c[1] for c in cmd])
    st_t = np.array([s[0] for s in st]); sq = np.array([s[1] for s in st]); tau = np.array([s[2] for s in st])
    dur = st_t[-1] - st_t[0]
    # compare each state sample with the most recent command
    idx = np.searchsorted(ct, st_t, side="right") - 1; ok = idx >= 0
    err = np.abs(sq[ok] - cq[idx[ok]]); worst = err.max(axis=0)
    # command final value and when the command stopped changing
    final = cq[-1]; moving = np.where(np.abs(cq - final).max(axis=1) > 1e-3)[0]
    t_cmd_end = ct[moving[-1]] if len(moving) else ct[0]
    after = st_t >= t_cmd_end; e_after = np.abs(sq - cq[idx.clip(0)]).max(axis=1)
    settle = None
    for k in np.where(after)[0]:
        if np.all(e_after[k:] < 0.02): settle = st_t[k] - t_cmd_end; break
    print(f"  {side} {label}: state {len(st)/dur:.0f} Hz, cmd {len(cmd)/(ct[-1]-ct[0]):.0f} Hz; max |state-cmd| during motion {err.max():.4f} rad (per motor {np.round(worst,3).tolist()});"
          f" settle (<0.02 rad) {settle if settle is None else round(settle,3)} s after the command stops; final error vs named state {np.abs(sq[-1]-np.array(expect)).max():.4f} rad; max |tau_est| {np.abs(tau).max():.2f} Nm")
    return err.max(), settle, len(st) / dur

def main():
    rclpy.init(); n = N(); assert n.mg.wait_for_server(30)
    n.spin(1.0); ok = True; worst = 0.0; settles = []; rates = []
    # the arms start resting on the hips (limp before the bridge starts): move them to the free 'ready' pose first, else 'close' collides with the hip links
    print('  arms -> ready:', 'ok' if n.go('both_arms', named('both_arms', 'ready')) else 'FAILED'); n.spin(2.0)
    for side in ("left", "right"):
        group = f"{side}_hand"; op, cl = named(group, "open"), named(group, "close")
        names = [f"{side}_hand_{k}_joint" for k in DEX3]
        for label, tgt in (("open->close", cl), ("close->open", op)):
            n.cmd[side] = []; n.st[side] = []; n.rec = True
            good = n.go(group, tgt); n.spin(2.0); n.rec = False
            e, s, r = analyse(n, side, 0, label, [tgt[j] for j in names])
            print(f"     [{'PASS' if good else 'FAIL'}] MoveIt {group} {label}"); ok = ok and good
            worst = max(worst, e); settles.append(s if s is not None else 9e9); rates.append(r)
    print(f"SUMMARY: state rate min {min(rates):.0f} Hz; max tracking error {worst:.4f} rad; worst settle {max(settles):.3f} s")
    rclpy.shutdown(); sys.exit(0 if ok else 1)
main()
