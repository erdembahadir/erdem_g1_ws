#!/usr/bin/env python3
"""Passive recorder for arm_sdk and lowcmd runs (subscribes only): the command topic, /g1_arm_bridge/diagnostics, /lowstate and the /arm_sdk and
/lowcmd publisher counts. For lowcmd topics "weight" is the gain ramp (left shoulder kp / 40) and damping samples (kp 0) are reported apart.
With --csv it also runs g1_fulllog.py next to it: all 29 motors, IMU, gains, feed-forward torque, bridge state, in <file without _record.csv>_low{state,cmd}.csv.gz.
Usage: g1_armsdk_record.py [--topic /arm_sdk_dryrun | /lowcmd_dryrun] [--csv file]   Stop with Ctrl-C (or SIGTERM): prints the summary."""
import argparse, os, signal, subprocess, sys, time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray
from unitree_hg.msg import LowCmd, LowState

ap = argparse.ArgumentParser()
ap.add_argument("--topic", default="/arm_sdk_dryrun")
ap.add_argument("--csv")
a = ap.parse_args()
LOWCMD = "lowcmd" in a.topic
full = None
if a.csv:   # own session: it is stopped by closing its stdin, not by our signals, and it ends by itself if we die
    prefix = a.csv[:-4] if a.csv.endswith(".csv") else a.csv
    prefix = prefix[:-7] if prefix.endswith("_record") else prefix
    full = subprocess.Popen([sys.executable, "-u", os.path.join(os.path.dirname(os.path.abspath(__file__)), "g1_fulllog.py"), "--topic", a.topic, "--prefix", prefix],
                            stdin=subprocess.PIPE, start_new_session=True)
JOINTS = ["waist_yaw", "waist_roll", "waist_pitch"] + [f"{s}_{j}" for s in ("L", "R") for j in ("sh_pitch", "sh_roll", "sh_yaw", "elbow", "wr_roll", "wr_pitch", "wr_yaw")]
rclpy.init()
n = rclpy.create_node("g1_armsdk_record")
cmds, diags, counts, q = [], [], [], [None]
be = QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT)


def on_cmd(m, info):
    # source timestamp from the writer: independent of this process's scheduling
    cmds.append((info["source_timestamp"] * 1e-9, m.motor_cmd[15].kp / 40.0 if LOWCMD else m.motor_cmd[29].q, [m.motor_cmd[i].q for i in range(12, 29)], list(q[0]) if q[0] else None,
                 any(m.motor_cmd[i].kp or m.motor_cmd[i].q or m.motor_cmd[i].tau for i in range(12)),
                 LOWCMD and all(c.kp == 0.0 and c.tau == 0.0 for c in list(m.motor_cmd)[:29]),
                 [m.motor_cmd[i].kd for i in range(29)] if LOWCMD else None))


n.create_subscription(LowCmd, a.topic, on_cmd, be)
n.create_subscription(LowState, "/lowstate", lambda m: q.__setitem__(0, [m.motor_state[i].q for i in range(12, 29)]), 1)
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diags.append((time.time(), {v.key: v.value for v in m.status[0].values})), 100)


def count():
    c = (n.count_publishers("/arm_sdk"), n.count_publishers("/lowcmd"))
    if not counts or counts[-1][1] != c:
        counts.append((time.time(), c))
        print(f"publisher counts: /arm_sdk {c[0]}, /lowcmd {c[1]}", flush=True)


n.create_timer(0.2, count)
last = [None]
n.create_timer(0.1, lambda: diags and diags[-1][1]["state"] != last[0] and (print(f"state {diags[-1][1]['state']} weight {float(diags[-1][1]['weight']):.2f}", flush=True), last.__setitem__(0, diags[-1][1]["state"])))


stopping = []


def stop(*_):   # only set a flag: an exception raised here can surface inside a message conversion and be swallowed below
    stopping.append(True)


signal.signal(signal.SIGTERM, stop)
signal.signal(signal.SIGINT, stop)
rx_errors = 0
try:
    while rclpy.ok() and not stopping:
        try:
            rclpy.spin_once(n, timeout_sec=0.1)
        except RuntimeError:   # rclpy can fail to convert a sample while its writer disappears: keep what we have and go on
            rx_errors += 1
except (KeyboardInterrupt, ExternalShutdownException):
    pass
signal.signal(signal.SIGINT, signal.SIG_IGN)
if full:
    full.stdin.close()   # it finishes its files while we compute the summary
print("\n===== summary")
print(f"messages on {a.topic}: {len(cmds)}")
if rx_errors:
    print(f"receive errors ignored: {rx_errors}")
print(f"/arm_sdk publisher counts seen: {sorted(set(c[0] for _, c in counts))}; /lowcmd: {sorted(set(c[1] for _, c in counts))}")
if cmds:
    # split into engagements (gap > 0.2 s)
    runs = [[cmds[0]]]
    for c in cmds[1:]:
        (runs.append([c]) if c[0] - runs[-1][-1][0] > 0.2 else runs[-1].append(c))
    for k, r in enumerate(runs):
        t0 = r[0][0]
        damp = [c for c in r if c[5]]
        if damp:
            print(f"  damping (kp 0, tau 0, 29 motors): {len(damp)} msgs, {damp[-1][0] - damp[0][0]:.2f} s, last message is damping: {r[-1][5]}")
            kd = damp[-1][6]
            print(f"  damping kd: legs {min(kd[:12]):.1f}-{max(kd[:12]):.1f}, waist {min(kd[12:15]):.1f}-{max(kd[12:15]):.1f}, arms {min(kd[15:29]):.1f}-{max(kd[15:29]):.1f}")
        r = [c for c in r if not c[5]] or r
        t0 = r[0][0]
        w = [c[1] for c in r]
        up = next((c[0] - t0 for c in r if c[1] >= 0.999), None)
        down = next((c[0] for c in reversed(r) if c[1] >= 0.999), None)
        zero = next((c[0] for c in (damp if LOWCMD else r) if down and c[0] > down and (LOWCMD or c[1] <= 0.0)), None)
        step = max((max(abs(x - y) for x, y in zip(b[2], c[2])) for b, c in zip(r, r[1:])), default=0.0)
        vel, j = 0.0, 0
        for i in range(len(r)):   # velocity over >= 0.1 s windows
            while r[i][0] - r[j][0] > 0.1 and j + 1 < i and r[i][0] - r[j + 1][0] >= 0.1:
                j += 1
            if r[i][0] - r[j][0] >= 0.1:
                vel = max(vel, max(abs(x - y) for x, y in zip(r[i][2], r[j][2])) / (r[i][0] - r[j][0]))
        first = r[0]
        e0 = max(abs(x - y) for x, y in zip(first[2], first[3])) if first[3] else float("nan")
        ei = max((max(abs(x - y) for x, y in zip(c[2], c[3])) for c in r if c[3] and c[0] - t0 < 3.0), default=float("nan"))
        e = max((max(abs(x - y) for x, y in zip(c[2], c[3])) for c in r if c[3]), default=float("nan"))
        print(f"engagement {k}: {len(r)} msgs, {r[-1][0] - t0:.2f} s, rate {len(r) / max(r[-1][0] - t0, 1e-6):.0f} Hz")
        print(f"  weight: first {w[0]:.4f}, max {max(w):.3f}, last {w[-1]:.3f}; reached 1 after {up if up is None else round(up, 2)} s; 1 -> 0 in {round(zero - down, 2) if zero else None} s; "
              f"max weight step {max((abs(y - x) for x, y in zip(w, w[1:])), default=0):.4f}")
        print(f"  |command - measured| [rad]: first message {e0:.4f}, max during first 3 s {ei:.4f}, max overall {e:.4f}")
        print(f"  command velocity: max {vel:.3f} rad/s (0.1 s windows), max step between messages {step:.5f} rad")
        per = [max((abs(b[2][i] - x[2][i]) for x, b in zip(r, r[1:])), default=0.0) for i in range(17)]
        print("  max step per joint [mrad]: " + " ".join(f"{name}={1000 * v:.3f}" for name, v in zip(JOINTS, per)))
        print(f"  legs (0-11) non-zero in any message: {any(c[4] for c in r)} (expected {LOWCMD})")
if diags:
    print(f"diagnostics: {len(diags)} msgs, {len(diags) / max(diags[-1][0] - diags[0][0], 1e-6):.1f} Hz, foreign_messages {diags[-1][1]['foreign_messages']}")
if a.csv and cmds:
    with open(a.csv, "w") as f:
        f.write("t,weight," + ",".join(f"cmd{i}" for i in range(12, 29)) + "," + ",".join(f"q{i}" for i in range(12, 29)) + "\n")
        for c in cmds:
            f.write(",".join(f"{v:.6f}" for v in [c[0], c[1], *c[2], *(c[3] or [float('nan')] * 17)]) + "\n")
    print("csv:", a.csv)
if full:
    try:
        if full.wait(8) != 0:
            print(f"full log: FAILED (exit {full.returncode}), see above")
    except subprocess.TimeoutExpired:
        full.terminate()
        print("full log: did not finish in 8 s, sent SIGTERM")
