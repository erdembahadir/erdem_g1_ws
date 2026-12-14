#!/usr/bin/env python3
"""Replay test on recorded REAL robot data: ros2 bag play (/lowstate, /dex3/*/state) into the bridge in lowcmd DRY RUN. No simulator, nothing real.
    python3 scripts/tools/g1_replay_test.py [bag dir]        inside a g1 SIM shell (loopback); default bags/2026-12-07_idle_handmove
The recording: ~20 s still, then the left arm moved by hand."""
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
assert os.environ.get("G1_MODE") == "sim", "simulator shell only: this test commands the motors"
OUT = os.environ.get("G1_TEST_OUT", "/tmp")
HAND = []   # the recording has the real topic names /dex3/*/state (the bridge default)
BAG = sys.argv[1] if len(sys.argv) > 1 else f"{WS}/bags/2026-12-07_idle_handmove"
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


def bridge(log, mode="dry"):
    diag.clear()   # a previous bridge's last IDLE must not count
    return start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", mode, *HAND], log, stdin="live\n")


def created(log, timeout=30):
    """the bridge loads its collision model before it creates its publisher"""
    t0 = time.time()
    while time.time() - t0 < timeout:
        if "created" in open(f"{OUT}/{log}").read() and diag.get("state") == "IDLE":
            return True
        spin(0.1)
    return False


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


rclpy.init()
n = rclpy.create_node("g1_armsdk_test")
diag, js, cmds, hist = {}, {}, [], []


def on_cmd(m, info):   # writer timestamp: velocity does not depend on when this process got to run
    cmds.append((info["source_timestamp"] * 1e-9, m.motor_cmd[15].kp, [m.motor_cmd[i].q for i in range(29)], [(c.kp, c.kd, c.tau, c.mode) for c in list(m.motor_cmd)[:29]], m.mode_machine))


n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: (diag.update({v.key: v.value for v in m.status[0].values}), hist.append((time.time(), diag["state"], float(diag["weight"])))), 50)
n.create_subscription(JointState, "/joint_states", lambda m: js.update(zip(m.name, m.position)), 10)
n.create_subscription(LowCmd, "/lowcmd_dryrun", on_cmd, QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT))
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


def velocity(r):   # command velocity of all 29 q (position-controlled samples only)
    r = [c for c in r if c[1] > 0]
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



def damping(c):
    return all(k == 0.0 and abs(d - (8.0 if i >= 15 else 1.0)) < 1e-6 and t == 0.0 and mode == 1 for i, (k, d, t, mode) in enumerate(c[3]))   # arms kd 8, legs+waist 1


def damp_span():
    d = [c[0] for c in cmds if damping(c)]
    return (d[-1] - d[0]) if d else 0.0


def wait_exit(p, timeout=20):
    t0 = time.time()
    while p.poll() is None and time.time() - t0 < timeout:
        spin(0.05)
    spin(0.3)
    return p.poll()



def player(log, offset=0.0):   # the recording holds a real L2+B press at 27.75 s: only the e-stop case may play across it
    return start(["ros2", "bag", "play", "--disable-keyboard-controls", "--start-offset", str(offset), BAG], log)


meas, rx = {}, []
from unitree_hg.msg import LowState
n.create_subscription(LowState, "/lowstate", lambda m: (meas.__setitem__("q", [m.motor_state[i].q for i in range(29)]), meas.__setitem__("mm", m.mode_machine)), 1)
jsn = []
n.create_subscription(JointState, "/joint_states", lambda m: jsn.append((time.time(), len(m.name))), 100)
PROFILE_KP = [60, 60, 60, 100, 40, 40, 60, 60, 60, 100, 40, 40, 60, 40, 40] + [40] * 14
try:
    start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat.log")   # the bridge needs it to engage
    assert n.count_publishers("/lowcmd") == 0 and n.count_publishers("/lowstate") == 0, "something else is running on this domain"
    b = bridge("rp_bridge.log")
    t_play = time.time()
    p = player("rp_play.log")
    print("== still section: diagnostics, joint states, no command publishers")
    check("bridge reaches IDLE on the replayed state", wait_state("IDLE", 15))
    spin(1.5)
    hist.clear(); jsn.clear(); spin(1.0)
    check("diagnostics ~50 Hz", 45 <= len(hist) <= 55, f"({len(hist)} Hz)")
    check("/joint_states 43 joints ~100 Hz", 90 <= len(jsn) <= 110 and {k for _, k in jsn} == {43}, f"({len(jsn)} Hz)")
    check("diagnostics sane", diag["dry_run"] == "true" and float(diag["lowstate_age_s"]) < 0.05 and float(diag["weight"]) == 0 and diag["foreign_messages"] == "0",
          f"(age {diag['lowstate_age_s']} s)")
    check("no publisher on /lowcmd or /dex3/*/cmd", sum(n.count_publishers(x) for x in ("/lowcmd", "/dex3/left/cmd", "/dex3/right/cmd")) == 0)
    check("nothing on /lowcmd_dryrun before engage", len(cmds) == 0)
    ok, _ = send(LJ, [(1.0, [js[j] for j in LJ])])
    check("trajectory rejected before engage", not ok)

    print("== engage / RAMP_IN")
    q_engage = list(meas["q"]); cmds.clear(); engage_ok("replay"); spin(0.2)
    ramp = [c for c in cmds if c[1] < 39.999]
    check("gains ramp from 0 over ~3 s", cmds[0][3][15][0] < 0.5 and 2.8 < ramp[-1][0] - cmds[0][0] < 3.3, f"({ramp[-1][0] - cmds[0][0]:.2f} s)")
    check("full gains = profile", [g[0] for g in cmds[-1][3]] == PROFILE_KP)
    d0 = max(abs(a - b) for a, b in zip(cmds[0][2], q_engage))
    check("first command = recorded pose", d0 < 0.02, f"(max diff {d0:.4f} rad)")
    check("command constant during ramp-in", max(abs(a - b) for c in cmds for a, b in zip(c[2], cmds[0][2])) < 1e-6)
    check("every message: mode_machine = recorded, mode 1, tau 0", {c[4] for c in cmds} == {meas["mm"]} and all(g[3] == 1 and g[2] == 0 for c in cmds for g in c[3]))

    print("== first-point rejection and velocity cap on real state")
    ok, _ = send(LJ, [(1.0, [js[j] + (0.08 if j == "left_elbow_joint" else 0) for j in LJ])])
    check("first point 0.08 rad off is rejected", not ok)
    q = [js[j] for j in LJ]; tgt = list(q); tgt[3] += -0.8 if q[3] > 0.5 else 0.8
    cmds.clear(); t0 = time.time()
    ok, res = send(LJ, [(0.0, q), (0.4, tgt)])
    v = velocity(cmds)
    check("0.8 rad in 0.4 s is slowed to <= 0.5 rad/s", ok and v <= 0.51 and time.time() - t0 > 1.5, f"(max {v:.3f} rad/s, {time.time() - t0:.2f} s, '{res.error_string}')")

    print("== release: return, damping content")
    hist.clear(); cmds.clear(); call(release_c)
    check("released to IDLE", wait_state("IDLE", 20))
    t_rel = time.time() - t_play
    spin(0.3)
    d = [c for c in cmds if damping(c)]
    check("damping: kp 0, kd 8 arms / 1 legs+waist, tau 0, mode 1, all 29 motors, >= 0.5 s, last message", d and damping(cmds[-1]) and d[-1][0] - d[0][0] >= 0.5, f"({len(d)} msgs, {damp_span():.2f} s)")
    check("damping carries mode_machine and q = measured", {c[4] for c in d} == {meas["mm"]} and max(abs(a - b) for a, b in zip(d[-1][2], meas["q"])) < 0.05)
    check("returned first (shoulders out, the other joints to the engage pose), <= 0.5 rad/s", any(s == "RETURNING" for _, s, _ in hist) and velocity(cmds) <= 0.51 and t_rel < 25
          and max(abs(a - b) for i, (a, b) in enumerate(zip([c for c in cmds if not damping(c)][-1][2], q_engage)) if i not in (16, 23)) <= 0.101)   # not the shoulder rolls

    print("== the arm is moved by hand (recorded)")
    stop(p); spin(0.5); p = player("rp_play_moved.log", offset=14.0); t_play = time.time() - 14.0
    spin(1.0); engage_ok("moved"); spin(0.2)
    spin(1.0)   # drain queued command messages before taking the reference
    held = list(cmds[-1][2])
    start_q = {j: js[j] for j in LJ}
    cmds.clear()
    while max(abs(js[j] - start_q[j]) for j in LJ) < 0.3 and time.time() - t_play < 80:
        spin(0.1)
    moved = max(abs(js[j] - start_q[j]) for j in LJ)
    spin(0.2)
    check("recorded motion seen", moved >= 0.3, f"({moved:.2f} rad at bag t={time.time() - t_play:.0f} s)")
    drift = max(abs(a - b) for c in cmds for a, b in zip(c[2], held))
    check("command does not follow the measurement", drift < 1e-6, f"(max command change {drift:.6f} rad over {len(cmds)} msgs)")
    check("diagnostics report the deviation", float(diag["max_error_rad"]) > 0.25, f"(max_error_rad {float(diag['max_error_rad']):.2f})")
    ok, _ = send(LJ, [(1.0, [start_q[j] for j in LJ])])
    check("goal from the old state is rejected", not ok)

    call(release_c); wait_state("IDLE", 10)   # still at the engage pose: nothing to return

    print("== Ctrl-C while engaged: damping on exit")
    stop(p); p = player("rp_play_sigint.log"); spin(3.0)   # from the start again
    engage_ok("sigint"); cmds.clear(); os.killpg(b.pid, signal.SIGINT)
    code = wait_exit(b)
    check("damping then exit 0", code == 0 and cmds and damping(cmds[-1]) and damp_span() >= 0.5, f"(exit {code}, {damp_span():.2f} s)")
    stop(p)

    print("== the recording stops while engaged (stale /lowstate)")
    spin(1.0)
    b = bridge("rp_bridge2.log"); p = player("rp_play2.log")
    check("bridge up again", created("rp_bridge2.log")); spin(0.5); engage_ok("stale")
    hist.clear(); cmds.clear(); os.killpg(p.pid, signal.SIGINT)
    check("DAMPING and IDLE", wait_state("IDLE", 8) and any(s == "DAMPING" for _, s, _ in hist) and not any(s == "RETURNING" for _, s, _ in hist) and damping(cmds[-1]),
          f"(damping {damp_span():.2f} s)")
    stop(b)

    print("== the recorded REAL L2+B press (bag t = 27.75 s) stops the bridge")
    spin(1.0)
    b = bridge("rp_bridge3.log"); p = player("rp_play3.log", offset=17.0)
    check("bridge up for the L2+B case", created("rp_bridge3.log")); spin(0.5); engage_ok("estop"); cmds.clear()
    check("STOPPED by the recorded press", wait_state("STOPPED", 15))
    spin(1.5)
    check("only damping after it", bool(cmds) and damping(cmds[-1]) and 0.5 <= damp_span() <= 1.3, f"(damping {damp_span():.2f} s)")
finally:
    for pr in procs:
        stop(pr)
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
