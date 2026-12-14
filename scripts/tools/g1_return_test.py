#!/usr/bin/env python3
"""The bridge's safe return (release, Ctrl-C once, release after link loss) with a FAKE robot that SAGS under gravity (pinocchio, gravity comp off) and
sinks on damping, starting at the real resting pose. Measured joints are recorded and the hand/wrist-to-body clearance is computed along the whole path.
Inside a g1 SIM shell with NO simulator, laptop launch or zenoh running:   python3 scripts/tools/g1_return_test.py      (several minutes)"""
import math, os, signal, subprocess, sys, threading, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import g1_return_geometry as G
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from control_msgs.action import FollowJointTrajectory as FJT
from diagnostic_msgs.msg import DiagnosticArray
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from unitree_hg.msg import LowCmd, LowState, HandState, MotorState

WS = os.environ["G1_WS"]
assert os.environ.get("G1_MODE") == "sim", "simulator shell only"
OUT = os.environ.get("G1_TEST_OUT", "/tmp")
procs, fails = [], []


def start(cmd, log, stdin=None):
    p = subprocess.Popen(cmd, stdout=open(f"{OUT}/{log}", "w"), stderr=subprocess.STDOUT, start_new_session=True,
                         stdin=subprocess.PIPE if stdin else subprocess.DEVNULL, env=dict(os.environ, PYTHONUNBUFFERED="1"))
    if stdin:
        p.stdin.write(stdin.encode()); p.stdin.close()
    p.log = f"{OUT}/{log}"
    procs.append(p)
    return p


def stop(p, t=20):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(t)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    return p.poll()


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


model = G.Model()
LIM = np.array([(model.model.lowerPositionLimit[model.qi[n]], model.model.upperPositionLimit[model.qi[n]]) for n in G.NAMES])
q = np.zeros(29)
q[15:] = G.REST_ARMS
gains = {"kp": np.zeros(29), "kd": np.zeros(29), "tau": np.zeros(29), "cmd": q.copy(), "live": False}
sag = {"on": True}
hist = []       # (time, state, measured arms, commanded arms, kp of left elbow)
cmds = []       # every LowCmd received: (time, kp of left elbow, commanded arms)
diag = {}
rclpy.init()
robot = rclpy.create_node("g1_fake_robot")
n = rclpy.create_node("g1_return_test")
sp = robot.create_publisher(LowState, "/lowstate", 10)
hp = {s: robot.create_publisher(HandState, f"/dex3/{s}/state", 10) for s in ("left", "right")}
hand = {s: [G.HANDS[f"{s}_hand_{f}"] for f in (["thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1"] if s == "left"
        else ["thumb_0", "thumb_1", "thumb_2", "index_0", "index_1", "middle_0", "middle_1"])] for s in ("left", "right")}
last = [time.time(), 0.0]


def tick():
    now = time.time()
    dt, last[0] = min(now - last[0], 0.004), now
    if gains["live"]:
        a = slice(15, 29)
        if sag["on"]:   # overdamped motor: kd dq = kp (q_cmd - q) + tau - gravity
            g = model.gravity(q[a])
            kp, kd = gains["kp"][a], np.maximum(gains["kd"][a], 0.5)
            q[a] = np.clip(q[a] + dt * np.clip((kp * (gains["cmd"][a] - q[a]) + gains["tau"][a] - g) / kd, -6, 6), LIM[:, 0], LIM[:, 1])
        elif gains["kp"][18] > 0:
            q[a] = gains["cmd"][a]
    s = LowState(); s.mode_machine = 5; s.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
    for i in range(29):
        s.motor_state[i].q = float(q[i])
    s.wireless_remote = [0x55, 0x51] + [0] * 38
    sp.publish(s)
    for side, p in hp.items():
        h = HandState(); h.motor_state = [MotorState(q=float(v)) for v in hand[side]]; p.publish(h)
    if now - last[1] > 0.05:
        last[1] = now
        hist.append((now, diag.get("state"), q[15:].copy(), gains["cmd"][15:].copy(), gains["kp"][18]))


def on_cmd(m):
    for i in range(29):
        c = m.motor_cmd[i]
        gains["kp"][i], gains["kd"][i], gains["tau"][i], gains["cmd"][i] = c.kp, c.kd, c.tau, c.q
    gains["live"] = True
    cmds.append((time.time(), float(gains["kp"][18]), gains["cmd"][15:].copy()))


robot.create_subscription(LowCmd, "/lowcmd", on_cmd, 100)
robot.create_timer(0.002, tick)
ex = SingleThreadedExecutor(); ex.add_node(robot)
alive = [True]


def run_robot():
    while alive[0]:
        ex.spin_once(timeout_sec=0.01)


th = threading.Thread(target=run_robot, daemon=True)
th.start()
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 50)
clients = [ActionClient(n, FJT, f"/{s}_arm_controller/follow_joint_trajectory") for s in ("left", "right")]


def spin(s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.01)


def wait(cond, timeout=20):
    end = time.time() + timeout
    while time.time() < end:
        spin(0.05)
        if cond():
            return True
    return False


def call(name):
    c = n.create_client(Trigger, f"/g1_arm_bridge/{name}")
    c.wait_for_service(10)
    f = c.call_async(Trigger.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    return f.result()


def move(arms):
    """both arms to a 14-joint pose, straight in joint space from the measured one"""
    here = q[15:].copy()
    T = float(np.max(np.abs(arms - here))) / 0.4 + 1.0
    results = []
    for s, c in enumerate(clients):
        c.wait_for_server(10)
        sl = slice(7 * s, 7 * s + 7)
        g = FJT.Goal(); g.trajectory.joint_names = G.NAMES[sl]
        for t, v in ((0.0, q[15:][sl]), (T, arms[sl])):
            p = JointTrajectoryPoint(positions=[float(x) for x in v]); p.time_from_start.sec = int(t); p.time_from_start.nanosec = int((t % 1) * 1e9)
            g.trajectory.points.append(p)
        f = c.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
        if not f.result().accepted:
            return False
        results.append(f.result().get_result_async())
    for r in results:
        rclpy.spin_until_future_complete(n, r, timeout_sec=T + 20)
    spin(0.3)
    return True


REST = np.array(G.REST_ARMS)
OUT_POSE = REST.copy(); OUT_POSE[1] += math.radians(40); OUT_POSE[8] -= math.radians(20)
READY = np.array([0.0, 0.45, 0.0, 0.3, 0, 0, 0, 0.0, -0.45, 0.0, 0.3, 0, 0, 0])
RVIZ = np.array([-0.8, 0.5, 0.0, 0.3, 0, 0, 0, -0.6, -0.6, 0.3, 0.6, 0, 0, 0])
SRDF = np.array([-0.3, 0.15, 0, 0, 0, 0, 0, -0.3, -0.15, 0, 0, 0, 0, 0])
HARD = np.array([-0.62, 1.04, -1.8, 0.16, -1.89, -1.35, -0.92, -0.8, -0.5, 0.58, -0.25, -0.42, 0.11, -0.54])   # worst pose of the offline sweep
FRONT = np.array([0.08, 0.7, -0.66, -0.1, 0.98, 0.41, -0.52, -0.8, -0.5, 0.3, 0.6, 0, 0, 0])   # a pose where the joint order matters
# poses whose full path the bridge must refuse (from the offline sweep): left arm overhead behind the back (the full path takes the wrist to the
# head), and a right arm whose joints cannot come back without the hand reaching the body. Neither may get any powered motion.
BEHIND = OUT_POSE.copy(); BEHIND[:7] = [-2.86, -1.08, 1.6, 0.86, -1.12, 0.63, -1.19]
TUCKED = OUT_POSE.copy(); TUCKED[1] = 0.84; TUCKED[7:] = [0.18, -1.1, 0.83, -0.1, 1.15, 0.32, 0.25]
heart = None
segments = []   # (label, history of the return)


def bridge(log):
    global heart
    wait(lambda: n.count_publishers("/lowcmd") == 0, 15)
    gains["live"] = False; q[15:] = REST; diag.clear()
    b = start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", "live"], log, stdin="live\n")
    check("bridge up", wait(lambda: "created" in open(b.log).read() and "heartbeat_age_s" in diag, 30))
    global current
    current = b
    return b


def engage(path):
    gains["live"] = False; q[15:] = REST; spin(0.5)
    ok = call("engage").success and wait(lambda: diag.get("state") == "ACTIVE", 8)
    for pose in path:
        ok = ok and move(pose)
    check("engaged and posed", ok and diag.get("state") == "ACTIVE", f"({diag.get('state')}, worst sag {np.max(np.abs(gains['cmd'][15:] - q[15:])):.3f} rad)")


def returned(label, trigger, moves=True, bridge_exits=None):
    """judged on the commands the fake robot received and the bridge log, not on diagnostics (they stop when the bridge exits)"""
    hist.clear(); cmds.clear()
    log0 = len(open(current.log).read())
    t0 = time.time()
    trigger()
    text = lambda: open(current.log).read()[log0:]
    ok = wait(lambda: "-> IDLE" in text() and (bridge_exits is None or bridge_exits.poll() is not None), 40)
    took = time.time() - t0
    spin(0.3)
    seg = list(hist)
    got = list(cmds)
    spin(3.0)   # sinking on the damping kd after the bridge went quiet
    check(f"{label}: reaches IDLE without TRACKING_ABORT", ok and "TRACKING_ABORT" not in text(), f"({took:.1f} s)")
    ramp = [c for c in got if 0.05 < c[1] < 39.9]   # kp between full and off
    moved = max((float(np.max(np.abs(c[2] - got[0][2]))) for c in got if c[1] >= 39.9), default=0.0)   # command change at full gain
    frozen = max((float(np.max(np.abs(c[2] - ramp[0][2]))) for c in ramp), default=9.0)
    check(f"{label}: kp ramps out over ~3 s with the command frozen", bool(ramp) and 2.6 <= ramp[-1][0] - ramp[0][0] <= 3.4 and frozen < 0.01,
          f"({ramp[-1][0] - ramp[0][0] if ramp else 0:.1f} s, command change during the ramp {frozen:.4f} rad)")
    ret = [h for h in seg if h[1] == "RETURNING"]
    if moves:
        err = max(float(np.max(np.abs(h[3] - h[2]))) for h in ret)
        print(f"      largest |command - measured| during the return: {err:.3f} rad, command moved {moved:.2f} rad")
    else:
        check(f"{label}: no return motion", moved < 0.01, f"({moved:.4f} rad)")
    for line in text().splitlines():
        if "return: " in line and "arm" in line:
            print("      " + line.split("]: ", 1)[-1][:200])
    segments.append((label, ret, [h for h in seg if h[1] == "RAMP_OUT"], hist[-1][2].copy(), moves))


try:
    heart = start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat.log")
    for sagging in (True, False):
        sag["on"] = sagging
        tag = "sag" if sagging else "no sag"
        print(f"== arms {'SAGGING (gravity comp off)' if sagging else 'following exactly'}")
        b = bridge(f"bridge_{'sag' if sagging else 'ideal'}.log")
        if sagging:
            engage([]); returned(f"{tag}, release right after engage", lambda: call("release"), moves=False)
        engage([OUT_POSE, READY]); returned(f"{tag}, after --ready", lambda: call("release"))
        engage([OUT_POSE, READY, RVIZ]); returned(f"{tag}, after a reaching move", lambda: call("release"))
        engage([OUT_POSE, READY, SRDF]); returned(f"{tag}, after SRDF both_arms ready", lambda: call("release"))
        engage([OUT_POSE, FRONT]); returned(f"{tag}, from the order-sensitive pose", lambda: call("release"))
        engage([OUT_POSE, HARD]); returned(f"{tag}, from the sweep's worst pose", lambda: call("release"))
        engage([OUT_POSE, TUCKED]); returned(f"{tag}, refused: tucked right arm", lambda: call("release"), moves=False)
        engage([OUT_POSE, BEHIND]); returned(f"{tag}, refused: left arm behind the back", lambda: call("release"), moves=False)
        if sagging:
            engage([OUT_POSE]); returned(f"{tag}, after shoulders-out only", lambda: call("release"), moves=False)
            engage([OUT_POSE, READY])
            stop(heart); check("LINK_LOST", wait(lambda: diag.get("state") == "LINK_LOST", 5))
            returned(f"{tag}, release after link loss", lambda: call("release"))
            heart = start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat2.log"); spin(3.0)
            engage([OUT_POSE, READY])
            returned(f"{tag}, Ctrl-C once", lambda: os.killpg(b.pid, signal.SIGINT), bridge_exits=b)
            check("exit code 0", wait(lambda: b.poll() is not None, 15) and b.poll() == 0, f"({b.poll()})")
        stop(b)
finally:
    for p in reversed(procs):
        stop(p)
    alive[0] = False
    th.join(2); rclpy.shutdown()

print("== clearance along the measured paths (hand and wrist to torso / pelvis / waist / head / legs)", flush=True)
for label, ret, ramp, sunk, moves in segments:
    low = {}
    for name, seg in (("return", ret[::3] + ret[-1:]), ("ramp", ramp[::6] + ramp[-1:])):
        d = [model.clearance(h[2], s)[0] for h in seg for s in ("left", "right")]
        low[name] = min(d) if d else None
    end = min(model.clearance(sunk, s)[0] for s in ("left", "right"))
    txt = ", ".join(f"{k} min {v * 100:.1f} cm" for k, v in low.items() if v is not None) + f", after sinking {end * 100:.1f} cm"
    if moves:
        check(f"{label}: >= 2 cm while the arms are driven back", low["return"] is not None and low["return"] >= 0.02, f"({txt})")
    else:
        print(f"      {label} (no motion): {txt}")
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
