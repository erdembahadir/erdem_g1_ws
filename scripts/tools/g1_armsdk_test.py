#!/usr/bin/env python3
"""End-to-end arm_sdk test in the simulator. Run with the emulating simulator up (scripts/run_sim.sh -a 1) inside a g1 SIM shell:
    python3 scripts/tools/g1_armsdk_test.py
Starts the bridge (docker/run_bridge_armsdk.sh live) and MoveIt (real.launch.py zenoh:=false) itself and stops them by process group."""
import os, signal, subprocess, sys, time
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from control_msgs.action import FollowJointTrajectory as FJT
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from unitree_hg.msg import LowCmd

WS = os.environ["G1_WS"]
assert os.environ.get("G1_MODE") == "sim", "simulator shell only: this test engages arm_sdk"
OUT = os.environ.get("G1_TEST_OUT", "/tmp")
HAND = ["-p", "hand_state_topic_left:=/lf/dex3/left/state", "-p", "hand_state_topic_right:=/lf/dex3/right/state"]
procs, fails = [], []


def start(cmd, log, stdin=None):
    p = subprocess.Popen(cmd, stdout=open(f"{OUT}/{log}", "w"), stderr=subprocess.STDOUT, start_new_session=True, stdin=subprocess.PIPE if stdin else subprocess.DEVNULL,
                         env=dict(os.environ, PYTHONUNBUFFERED="1"))
    if stdin:
        p.stdin.write(stdin.encode()); p.stdin.close()
    procs.append(p)
    return p


def stop(p, sig=signal.SIGINT, wait=20):
    if p.poll() is None:
        os.killpg(p.pid, sig)
        try:
            p.wait(wait)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    try:   # children (move_group) can outlive their launch parent: end the rest of the group
        time.sleep(1.0); os.killpg(p.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def bridge(log):
    return start(["bash", f"{WS}/docker/run_bridge_armsdk.sh", "live", *HAND], log, stdin="live\n")


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


rclpy.init()
n = rclpy.create_node("g1_armsdk_test")
diag, js, cmds, hist = {}, {}, [], []


def on_cmd(m, info):   # writer timestamp: velocity does not depend on when this process got to run
    cmds.append((info["source_timestamp"] * 1e-9, m.motor_cmd[29].q, [m.motor_cmd[i].q for i in range(12, 29)]))


n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: (diag.update({v.key: v.value for v in m.status[0].values}), hist.append((time.time(), diag["state"], float(diag["weight"])))), 50)
n.create_subscription(JointState, "/joint_states", lambda m: js.update(zip(m.name, m.position)), 10)
n.create_subscription(LowCmd, "/arm_sdk", on_cmd, QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT))
engage_c = n.create_client(Trigger, "/g1_arm_bridge/engage")
release_c = n.create_client(Trigger, "/g1_arm_bridge/release")
left = ActionClient(n, FJT, "/left_arm_controller/follow_joint_trajectory")
LJ = [f"left_{j}_joint" for j in "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()]


def spin(seconds):
    end = time.time() + seconds
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.02)


def wait_state(s, timeout=20):
    end = time.time() + timeout
    while time.time() < end:
        spin(0.05)
        if diag.get("state") == s:
            return True
    return False


def call(c):
    c.wait_for_service(10)
    f = c.call_async(Trigger.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    return f.result()


def send(names, points, wait=True):
    left.wait_for_server(10)
    g = FJT.Goal(); g.trajectory.joint_names = names
    for t, q in points:
        p = JointTrajectoryPoint(); p.positions = [float(v) for v in q]; p.time_from_start.sec = int(t); p.time_from_start.nanosec = int((t % 1) * 1e9); g.trajectory.points.append(p)
    f = left.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    h = f.result()
    if not h.accepted or not wait:
        return h.accepted, None
    r = h.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=30)
    return True, r.result().result


def velocity(r):
    v, j = 0.0, 0
    for i in range(len(r)):
        while j + 1 < i and r[i][0] - r[j + 1][0] >= 0.2:
            j += 1
        if r[i][0] - r[j][0] >= 0.2:
            v = max(v, max(abs(a - b) for a, b in zip(r[i][2], r[j][2])) / (r[i][0] - r[j][0]))
    return v


def engage_ok(label):
    r = call(engage_c)
    check(f"{label}: engage accepted", r.success, r.message)
    check(f"{label}: ACTIVE reached", wait_state("ACTIVE", 8))


try:
    start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat.log")   # the bridge needs it to engage
    print("== bridge start, no engage")
    b = bridge("bridge1.log")
    check("bridge reaches IDLE", wait_state("IDLE"))
    spin(1.5)
    check("nothing published before engage", len(cmds) == 0, f"({len(cmds)} msgs)")
    ok, _ = send(LJ, [(1.0, [js[j] for j in LJ])])
    check("goal rejected while not engaged", not ok)

    print("== engage / RAMP_IN")
    q0 = dict(js); cmds.clear()
    t0 = time.time()
    call(engage_c)
    worst = 0.0
    while diag.get("state") != "ACTIVE" and time.time() - t0 < 8:
        spin(0.02)
        if diag.get("state") == "RAMP_IN":
            worst = max(worst, float(diag["max_error_rad"]))
    ramp = time.time() - t0
    check("RAMP_IN -> ACTIVE", diag.get("state") == "ACTIVE", f"after {ramp:.2f} s, max |target - measured| {worst:.4f} rad, first weight {cmds[0][1]:.4f}")

    print("== start tolerance")
    ok, _ = send(LJ, [(1.0, [js[j] + (0.08 if j == "left_elbow_joint" else 0) for j in LJ])])
    check("first point 0.08 rad off is rejected", not ok)

    print("== velocity cap: elbow 0.8 rad requested in 0.4 s")
    q = [js[j] for j in LJ]; tgt = list(q); tgt[3] += -0.8 if q[3] > 0 else 0.8
    cmds.clear(); t0 = time.time()
    ok, res = send(LJ, [(0.0, q), (0.4, tgt)])
    dt = time.time() - t0
    v = velocity(cmds)
    check("trajectory slowed, command <= 0.5 rad/s", ok and v <= 0.51 and dt > 1.5, f"(max {v:.3f} rad/s, took {dt:.2f} s, result {res.error_code} '{res.error_string}')")

    print("== MoveIt (real.launch.py) arm tests")
    mg = start(["ros2", "launch", "g1_moveit_config", "real.launch.py", "zenoh:=false", "use_rviz:=False"], "moveit.log")
    cmds.clear()
    r = start(["python3", f"{WS}/scripts/tools/g1_moveit_test.py", "--arms-only"], "moveit_test.log")
    t0 = time.time()
    while r.poll() is None and time.time() - t0 < 400:
        spin(0.2)
    print("\n".join("    " + l[:170] for l in open(f"{OUT}/moveit_test.log").read().splitlines() if any(k in l for k in ("PASS", "FAIL", "RESULT", "final", "tip"))))
    spin(1.0)
    check("g1_moveit_test.py --arms-only", r.returncode == 0)
    check("command velocity during MoveIt <= 0.5 rad/s", velocity(cmds) <= 0.51, f"(max {velocity(cmds):.3f})")
    stop(mg)

    print("== release (RETURNING -> RAMP_OUT -> ZERO -> IDLE)")
    ok, _ = send(LJ, [(0.0, [js[j] for j in LJ]), (3.0, [js[j] + (0.5 if j == "left_shoulder_pitch_joint" else 0) for j in LJ])])
    hist.clear(); cmds.clear(); t0 = time.time()
    call(release_c)
    check("released to IDLE", wait_state("IDLE", 20), f"after {time.time() - t0:.2f} s")
    d = {s: [h[0] for h in hist if h[1] == s] for s in ("RETURNING", "RAMP_OUT", "ZERO")}
    print("    durations: " + ", ".join(f"{s} {v[-1] - v[0]:.2f} s" for s, v in d.items() if v))
    arm = [abs(cmds[-1][2][k] - q0[f"left_{j}_joint"]) for k, j in zip(range(3, 10), "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()) if j != "shoulder_roll"]
    check("final command = engage pose with the shoulder rolled out, weight 0", max(arm) < 0.005 and abs(cmds[-1][2][4] - max(0.85, q0["left_shoulder_roll_joint"])) < 0.005 and cmds[-1][1] == 0.0, f"(diff {max(arm):.4f} rad, roll {cmds[-1][2][4]:.3f})")
    check("release velocity <= 0.5 rad/s", velocity(cmds) <= 0.51, f"(max {velocity(cmds):.3f})")
    k = len(cmds); spin(1.0)
    check("publishing stopped after release", len(cmds) == k)

    print("== stale /lowstate (simulator process paused 1 s)")
    engage_ok("stale")
    sys.path.insert(0, "")
    sim = int([l.split("=")[1] for l in open(f"{WS}/.run/sim.pid") if l.startswith("pid=")][0])
    hist.clear(); os.kill(sim, signal.SIGSTOP); t0 = time.time()
    try:
        spin(1.0)
    finally:
        os.kill(sim, signal.SIGCONT)
    first = next((h[0] - t0 for h in hist if h[1] == "RAMP_OUT"), None)
    check("RAMP_OUT on stale lowstate", first is not None, f"({first if first is None else round(first * 1000)} ms after the pause)")
    check("back to IDLE", wait_state("IDLE", 8))
    ro = [h[0] for h in hist if h[1] == "RAMP_OUT"]

    print("== guard: silent foreign endpoint, then foreign messages")
    fp = n.create_publisher(LowCmd, "/arm_sdk", 1)
    spin(1.0)
    engage_ok("silent foreign endpoint")
    spin(2.0)
    check("stays ACTIVE with a silent foreign endpoint", diag["state"] == "ACTIVE")
    hist.clear(); t0 = time.time(); fp.publish(LowCmd())
    spin(0.5)
    first = next((h[0] - t0 for h in hist if h[1] == "RAMP_OUT"), None)
    check("one foreign message -> RAMP_OUT", first is not None, f"({first if first is None else round(first * 1000)} ms)")
    r = call(engage_c)
    check("engage refused during ramp-out", not r.success, r.message)
    check("IDLE after fault ramp", wait_state("IDLE", 8))
    ro = [h[0] for h in hist if h[1] == "RAMP_OUT"]
    print(f"    fault ramp-out lasted {ro[-1] - ro[0]:.2f} s")
    fp.publish(LowCmd()); spin(0.1)
    r = call(engage_c)
    check("engage refused right after a foreign message", not r.success, r.message)
    spin(1.5)

    print("== Ctrl-C while engaged and moved")
    engage_ok("sigint")
    send(LJ, [(0.0, [js[j] for j in LJ]), (1.5, [js[j] + (0.3 if j == "left_shoulder_pitch_joint" else 0) for j in LJ])])
    hist.clear(); cmds.clear(); t0 = time.time()
    os.killpg(b.pid, signal.SIGINT)
    while b.poll() is None and time.time() - t0 < 20:
        spin(0.05)
    spin(0.3)
    w = [c[1] for c in cmds]
    check("bridge exits only after ramping to 0", b.poll() is not None and w[-1] == 0.0 and max(abs(y - x) for x, y in zip(w, w[1:])) < 0.05,
          f"(exit {b.poll()} after {time.time() - t0:.2f} s, last weight {w[-1]})")

    print("== refuse to start with live foreign /arm_sdk traffic, and lowcmd mode with live /lowcmd traffic")
    for mode, topic in (("arm_sdk", "/arm_sdk"), ("lowcmd", "/lowcmd")):
        p = n.create_publisher(LowCmd, topic, 1)
        tm = n.create_timer(0.02, lambda p=p: p.publish(LowCmd()))
        if mode == "arm_sdk":
            x = bridge("bridge_refuse.log")
        else:
            x = start(["ros2", "launch", "g1_moveit_config", "sim.launch.py", "start_moveit:=False", "use_rviz:=False"], "bridge_refuse_lowcmd.log")
        t0 = time.time()
        while time.time() - t0 < 8:
            spin(0.1)
            if x.poll() is not None:
                break
        log = open(f"{OUT}/bridge_refuse{'_lowcmd' if mode == 'lowcmd' else ''}.log").read()
        check(f"{mode}: refuses at startup", "live command traffic at startup" in log and ("exit code 2" in log or x.poll() == 2), f"(exit {x.poll()})")
        stop(x); tm.cancel(); n.destroy_publisher(p); spin(1.0)
finally:
    for p in procs:
        stop(p)
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
