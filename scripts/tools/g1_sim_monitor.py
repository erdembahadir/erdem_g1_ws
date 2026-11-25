#!/usr/bin/env python3
"""Sim monitor for g1_arm_bridge tests. Usage (in `g1_shell.sh sim`): g1_sim_monitor.py <seconds>
Records for <seconds>: /joint_states (rate, joint count, per-joint drift from the first sample), /lowcmd (rate, motors 29-34 zero, crc, modes),
/dex3/{left,right}/cmd (rate, mode bytes, kp/kd, q min/max per motor, checked against the SRDF 'close'/'open' states), and the bridge's
arm_tracking_error / leg_waist_deviation / last_goal_max_tracking_error topics. Prints a summary and exits 0/1."""
import sys, time
import xml.etree.ElementTree as ET
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from unitree_hg.msg import LowCmd, HandCmd

SRDF = get_package_share_directory("g1_moveit_config") + "/config/g1.srdf"
DEX3 = ["thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1"]


def named(group, name):
    for gs in ET.parse(SRDF).getroot().iter("group_state"):
        if gs.get("group") == group and gs.get("name") == name:
            return {j.get("name"): float(j.get("value")) for j in gs.iter("joint")}


class M(Node):
    def __init__(self):
        super().__init__("g1_sim_monitor")
        self.t0 = time.time(); self.js_n = 0; self.js_first = None; self.js_dev = {}; self.js_names = None
        self.low_n = 0; self.low_bad = 0; self.low_modes = set(); self.low_pr = set()
        self.hand = {s: dict(n=0, modes=set(), kp=set(), kd=set(), qmin=[9] * 7, qmax=[-9] * 7) for s in ("left", "right")}
        self.track = 0.0; self.dev = 0.0; self.goal_err = []
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(LowCmd, "/lowcmd", self.on_low, 10)
        for s in ("left", "right"):
            self.create_subscription(HandCmd, f"/dex3/{s}/cmd", lambda m, s=s: self.on_hand(s, m), 10)
        self.create_subscription(Float64, "/g1_arm_bridge/arm_tracking_error", lambda m: setattr(self, "track", max(self.track, m.data)), 10)
        self.create_subscription(Float64, "/g1_arm_bridge/leg_waist_deviation", lambda m: setattr(self, "dev", max(self.dev, m.data)), 10)
        self.create_subscription(Float64, "/g1_arm_bridge/last_goal_max_tracking_error", lambda m: self.goal_err.append(m.data), 10)

    def on_js(self, m):
        self.js_n += 1; self.js_names = m.name
        if self.js_first is None: self.js_first = dict(zip(m.name, m.position))
        for n, p in zip(m.name, m.position):
            self.js_dev[n] = max(self.js_dev.get(n, 0.0), abs(p - self.js_first[n]))

    def on_low(self, m):
        self.low_n += 1; self.low_pr.add(m.mode_pr)
        if any(c.mode or c.q or c.kp or c.kd or c.tau for c in m.motor_cmd[29:35]) or m.crc == 0: self.low_bad += 1
        self.low_modes.update(c.mode for c in m.motor_cmd[:29])

    def on_hand(self, s, m):
        h = self.hand[s]; h["n"] += 1
        for k, c in enumerate(m.motor_cmd):
            h["modes"].add((k, c.mode)); h["kp"].add(round(c.kp, 3)); h["kd"].add(round(c.kd, 3))
            h["qmin"][k] = min(h["qmin"][k], c.q); h["qmax"][k] = max(h["qmax"][k], c.q)


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    rclpy.init(); m = M(); end = time.time() + dur
    while time.time() < end: rclpy.spin_once(m, timeout_sec=0.05)
    el = time.time() - m.t0; ok = True
    def chk(c, msg):
        nonlocal ok; ok = ok and c; print(f"  [{'PASS' if c else 'FAIL'}] {msg}")
    print(f"== monitor ({el:.1f} s)")
    chk(m.js_n > 0 and len(m.js_names) == 43, f"/joint_states: {m.js_n/el:.0f} Hz, {len(m.js_names) if m.js_names else 0} joints")
    body = {n: d for n, d in m.js_dev.items() if "_hand_" not in n}
    lw = {n: d for n, d in body.items() if not any(k in n for k in ("shoulder", "elbow", "wrist"))}
    wk = max(lw, key=lw.get) if lw else "-"
    print(f"     max drift over the run: legs+waist {max(lw.values()):.4f} rad ({wk}); arms {max(d for n, d in body.items() if n not in lw):.4f} rad; all 29 body joints {max(body.values()):.4f} rad")
    chk(m.low_n > 0, f"/lowcmd: {m.low_n/el:.0f} Hz, modes {sorted(m.low_modes)}, mode_pr {sorted(m.low_pr)}, motors 29-34 zero & crc set: {m.low_bad == 0}")
    chk(m.low_bad == 0, "no malformed /lowcmd")
    for s in ("left", "right"):
        h = m.hand[s]; exp = {(k, 0x10 | k) for k in range(7)}
        chk(h["n"] > 0 and h["modes"] == exp, f"/dex3/{s}/cmd: {h['n']/el:.0f} Hz, mode bytes {sorted('0x%02X' % v for _, v in sorted(h['modes']))}, kp {sorted(h['kp'])}, kd {sorted(h['kd'])}")
        op, cl = named(f"{s}_hand", "open"), named(f"{s}_hand", "close")
        names = [f"{s}_hand_{n}_joint" for n in DEX3]
        reached = []
        for k, n in enumerate(names):
            lo, hi = min(op[n], cl[n]), max(op[n], cl[n])
            reached.append(h["qmin"][k] <= lo + 0.01 and h["qmax"][k] >= hi - 0.01 if h["n"] else False)
        print(f"     q range per motor [{', '.join('%.2f..%.2f' % (a, b) for a, b in zip(h['qmin'], h['qmax']))}]")
        print(f"     close-state per motor [{', '.join('%.2f' % cl[n] for n in names)}]  reached over the run: {all(reached)} (only meaningful if hands were commanded)")
    print(f"     arm tracking error (target-state, incl. gravity sag) max {m.track:.4f} rad; leg/waist deviation max {m.dev:.4f} rad; per-goal max tracking errors {[round(x, 4) for x in m.goal_err]}")
    rclpy.shutdown(); sys.exit(0 if ok else 1)


main()
