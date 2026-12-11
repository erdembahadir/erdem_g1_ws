#!/usr/bin/env python3
"""Runtime gravity_comp_scale and g1_gravity_check_real.py, in the simulator. Needs a freshly started simulator (scripts/run_sim.sh), inside a g1
SIM shell:   python3 scripts/tools/g1_gravity_scale_test.py
The check tool must agree with the simulator's tau_est; its SIGN / MAG verdicts are tested against a fake bridge and fake /lowstate on
domain 9."""
import os, signal, subprocess, sys, time
import rclpy
import rclpy.context
import rclpy.executors
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from control_msgs.action import FollowJointTrajectory as FJT
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from unitree_hg.msg import LowCmd, LowState

WS = os.environ["G1_WS"]
assert os.environ.get("G1_MODE") == "sim", "simulator shell only: this test commands the motors"
OUT = os.environ.get("G1_TEST_OUT", "/tmp")
HANDS = ["-p", "hand_state_topic_left:=/lf/dex3/left/state", "-p", "hand_state_topic_right:=/lf/dex3/right/state"]
CHECK = ["python3", f"{WS}/scripts/tools/g1_gravity_check_real.py", "--seconds", "2"]
procs, fails = [], []


def start(cmd, log, stdin=None):
    p = subprocess.Popen(cmd, stdout=open(f"{OUT}/{log}", "w"), stderr=subprocess.STDOUT, start_new_session=True,
                         stdin=subprocess.PIPE if stdin else subprocess.DEVNULL, env=dict(os.environ, PYTHONUNBUFFERED="1"))
    if stdin:
        p.stdin.write(stdin.encode()); p.stdin.close()
    p.log = f"{OUT}/{log}"
    procs.append(p)
    return p


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


rclpy.init()
n = rclpy.create_node("g1_gravity_scale_test")
diag, js, cmds = {}, {}, []
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 10)
n.create_subscription(JointState, "/joint_states", lambda m: js.update(zip(m.name, m.position)), 10)
n.create_subscription(LowCmd, "/lowcmd", lambda m: cmds.append((time.time(), [m.motor_cmd[i].tau for i in range(29)])), qos_profile_sensor_data)


def spin(s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.01)


def wait_for(cond, timeout=20):
    end = time.time() + timeout
    while time.time() < end:
        spin(0.05)
        if cond():
            return True
    return False


def run(cmd, log, domain=None):
    p = start(["env", f"ROS_DOMAIN_ID={domain}", *cmd] if domain else cmd, log)
    wait_for(lambda: p.poll() is not None, 30)
    return p.poll(), open(p.log).read()


def set_scale(v):
    return run(["ros2", "param", "set", "/g1_arm_bridge", "gravity_comp_scale", v], "param.log")[1]


def arm_tau():
    return max(abs(t) for t in cmds[-1][1][15:29])


def call(name):
    c = n.create_client(Trigger, f"/g1_arm_bridge/{name}")
    c.wait_for_service(10)
    f = c.call_async(Trigger.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    return f.result()


try:
    assert n.count_publishers("/lowcmd") == 0, "something else is publishing /lowcmd"
    b = start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", "live", *HANDS], "bridge.log", stdin="live\n")
    start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat.log")
    check("IDLE", wait_for(lambda: diag.get("state") == "IDLE" and 0 <= float(diag.get("heartbeat_age_s", -1)) < 0.5, 30))
    spin(1)
    rc, text = run(CHECK + ["--model-only"], "model.log")
    check("model torques available while released", rc == 0 and "left_elbow_joint" in text)
    check("engage", call("engage").success and wait_for(lambda: diag.get("state") == "ACTIVE"))
    spin(1)
    check("starts OFF: tau 0 on all motors", float(diag["gravity_comp_scale"]) == 0 and all(t == 0 for c in cmds for t in c[1]))
    for target in ("0.5", "1.0", "0.0", "1.0"):
        cmds.clear(); t0 = time.time()
        ok = "successful" in set_scale(target)
        wait_for(lambda: abs(float(diag["gravity_comp_scale"]) - float(target)) < 1e-6, 10)
        spin(0.3)
        changing = [c for c in cmds if c[0] >= t0]
        step = max(max(abs(x - y) for x, y in zip(p[1][15:29], q[1][15:29])) for p, q in zip(changing, changing[1:]))
        first = next(i for i in range(1, len(changing)) if changing[i][1][15:29] != changing[0][1][15:29])
        last = max(i for i in range(1, len(changing)) if max(abs(x - y) for x, y in zip(changing[i][1][15:29], changing[-1][1][15:29])) > 0.02)
        dur = changing[last][0] - changing[first][0]
        check(f"scale -> {target}: ramped, no step", ok and dur >= 1.0 and step < 0.1, f"({dur:.2f} s, largest step {step:.4f} Nm, arm tau now {arm_tau():.2f} Nm)")
    check("legs and waist tau stay 0", all(t == 0 for c in cmds for t in c[1][:15]))
    for bad in ("1.5", "-0.1"):
        check(f"scale {bad} refused", "failed" in set_scale(bad).lower() and abs(float(diag["gravity_comp_scale"]) - 1.0) < 1e-6)
    def set_tol(v):
        return run(["ros2", "param", "set", "/g1_arm_bridge", "default_goal_tolerance", v], "tol.log")[1]
    check("goal tolerance 0.05 accepted and logged", "successful" in set_tol("0.05") and "0.150 -> 0.050 rad" in open(b.log).read())
    check("goal tolerance 0.5 refused", "failed" in set_tol("0.5").lower())
    check("gravity_comp_waist refused", "cannot change" in run(["ros2", "param", "set", "/g1_arm_bridge", "gravity_comp_waist", "true"], "p2.log")[1])
    spin(1)
    rc, text = run(CHECK, "check_sim.log")
    check("check tool against the sim: consistent", rc == 0 and "CONSISTENT on all" in text, text.strip().splitlines()[-1])

    left = ActionClient(n, FJT, "/left_arm_controller/follow_joint_trajectory")
    names = [f"left_{j}_joint" for j in "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()]
    left.wait_for_server(10)
    q = [js[j] for j in names]
    g = FJT.Goal(); g.trajectory.joint_names = names
    for t, v in ((0, q), (6, [x + (0.3 if k == 1 else 0) for k, x in enumerate(q)])):
        pt = JointTrajectoryPoint(positions=v); pt.time_from_start.sec = t; g.trajectory.points.append(pt)
    f = left.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    spin(0.5)
    check("change refused while a trajectory runs", "trajectory is running" in set_scale("0.0"))
    spin(6)
    cmds.clear()
    check("release: damping with tau 0", call("release").success and wait_for(lambda: diag.get("state") == "IDLE", 30) and all(t == 0 for t in cmds[-1][1]))
    os.killpg(b.pid, signal.SIGINT); b.wait(15); spin(1)

    print("== check tool against a fake bridge")
    ctx = rclpy.context.Context(); rclpy.init(context=ctx, domain_id=9)
    fake = rclpy.create_node("g1_fake_bridge", context=ctx)
    ex = rclpy.executors.SingleThreadedExecutor(context=ctx); ex.add_node(fake)
    gp = fake.create_publisher(JointState, "/g1_arm_bridge/gravity_check", 10)
    sp = fake.create_publisher(LowState, "/lowstate", qos_profile_sensor_data)
    dp = fake.create_publisher(DiagnosticArray, "/g1_arm_bridge/diagnostics", 10)
    arm = [f"{s}_{j}_joint" for s in ("left", "right") for j in "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()]
    model = [4.0, 2.0, 0.1, -3.0, 0.1, 1.0, 0.1] * 2
    for label, factor, expect, want in (("matching", lambda i: 1.2, 0, "CONSISTENT on all"), ("one sign flipped", lambda i: -1.0 if i == 3 else 1.0, 1, "left_elbow_joint (SIGN"),
                                        ("60 % too large", lambda i: 1.6 if i == 7 else 1.0, 1, "right_shoulder_pitch_joint (MAG)")):
        def tick():
            gp.publish(JointState(name=arm, position=model))
            s = LowState()
            for i in range(14):
                s.motor_state[15 + i].tau_est = float(model[i] * factor(i))
            sp.publish(s)
            st = DiagnosticStatus(name="g1_arm_bridge", values=[KeyValue(key=k, value=v) for k, v in (("state", "ACTIVE"), ("dry_run", "false"), ("gravity_comp_scale", "0.5"))])
            dp.publish(DiagnosticArray(status=[st]))
        tm = fake.create_timer(0.02, tick)
        p = start(["env", "ROS_DOMAIN_ID=9", *CHECK], f"check_{expect}_{label[:3]}.log")
        end = time.time() + 30
        while p.poll() is None and time.time() < end:
            ex.spin_once(timeout_sec=0.01)
        rc, text = p.poll(), open(p.log).read()
        fake.destroy_timer(tm)
        check(f"check tool, {label}", rc == expect and want in text, f"(exit {rc})")
        time.sleep(0.5)
finally:
    for p in reversed(procs):
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
