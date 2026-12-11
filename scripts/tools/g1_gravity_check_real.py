#!/usr/bin/env python3
"""Compare the bridge's model gravity torque (~/gravity_check, same model it feeds forward) with the measured motor_state.tau_est, per arm joint.
Subscribes only. Run INSIDE the Orin container while the bridge is ENGAGED and the arms hold still (any gravity_comp_scale, also 0.0: the motor
then supplies gravity through PD, so tau_est should still equal the model).
    python3 g1_gravity_check_real.py [--seconds 5]      exit 0 consistent, 1 not consistent / not judgeable
    python3 g1_gravity_check_real.py --model-only       print the model torques only (dry run: the motors do not hold, tau_est means nothing)
Flags: SIGN = opposite signs, MAG = magnitude off by more than 50 %. Joints where both are under --small Nm are not judged."""
import argparse, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from unitree_hg.msg import LowState

ARM = [f"{s}_{j}_joint" for s in ("left", "right") for j in ("shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow", "wrist_roll", "wrist_pitch", "wrist_yaw")]
ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
ap.add_argument("--seconds", type=float, default=5.0)
ap.add_argument("--small", type=float, default=0.5, help="Nm: below this in both, a joint is not judged")
ap.add_argument("--model-only", action="store_true")
a = ap.parse_args()

rclpy.init()
n = rclpy.create_node("g1_gravity_check_real")
model, est, vel, diag = {k: [] for k in ARM}, {k: [] for k in ARM}, [], {}
n.create_subscription(JointState, "/g1_arm_bridge/gravity_check", lambda m: [model[k].append(v) for k, v in zip(m.name, m.position) if k in model], 20)


def on_state(m):
    for i, k in enumerate(ARM):
        est[k].append(m.motor_state[15 + i].tau_est)
    vel.append(max(abs(m.motor_state[15 + i].dq) for i in range(14)))


n.create_subscription(LowState, "/lowstate", on_state, qos_profile_sensor_data)
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 10)
end = time.time() + 3
while time.time() < end and not (diag and model[ARM[0]] and vel):
    rclpy.spin_once(n, timeout_sec=0.1)
if not model[ARM[0]] or (not a.model_only and not vel):
    sys.exit("no /g1_arm_bridge/gravity_check or /lowstate: is the bridge running?")
for d in (*model.values(), *est.values(), vel):
    d.clear()
end = time.time() + a.seconds
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.02)

mean = lambda v: sum(v) / len(v)
print(f"bridge state {diag.get('state')}, dry_run {diag.get('dry_run')}, gravity_comp_scale {diag.get('gravity_comp_scale')}")
if a.model_only:
    print(f"{'joint':28s} {'model tau_g [Nm]':>17s}")
    for k in ARM:
        print(f"{k:28s} {mean(model[k]):+17.2f}")
    sys.exit(0)
if diag.get("state") != "ACTIVE" or diag.get("dry_run") == "true":
    sys.exit("NOT JUDGED: the bridge must be live and ACTIVE (otherwise the motors are not holding the arms and tau_est means nothing)")
if sorted(vel)[int(len(vel) * 0.95)] > 0.1:
    sys.exit("NOT JUDGED: the arms are moving (> 0.1 rad/s): hold still and run again")
print(f"{'joint':28s} {'model':>8s} {'tau_est':>8s} {'std':>6s} {'diff':>7s}  verdict")
bad, judged = [], 0
for k in ARM:
    m, e = mean(model[k]), mean(est[k])
    std = mean([(x - e) ** 2 for x in est[k]]) ** 0.5
    if abs(m) < a.small and abs(e) < a.small:
        verdict = "small, not judged"
    else:
        judged += 1
        flags = (["SIGN"] if m * e < 0 and min(abs(m), abs(e)) >= a.small else []) + (["MAG"] if abs(abs(e) - abs(m)) > 0.5 * abs(m) else [])
        verdict = " ".join(flags) or "ok"
        if flags:
            bad.append(f"{k} ({verdict})")
    print(f"{k:28s} {m:+8.2f} {e:+8.2f} {std:6.2f} {e - m:+7.2f}  {verdict}")
if bad:
    print(f"WARNING: NOT CONSISTENT on {len(bad)} of {judged} judged joints: {', '.join(bad)}\nDo NOT raise gravity_comp_scale; set it to 0.0.")
elif not judged:
    print("NOT JUDGED: every torque is under the threshold (tau_est dead?)")
else:
    print(f"CONSISTENT on all {judged} judged joints")
sys.exit(1 if bad or not judged else 0)
