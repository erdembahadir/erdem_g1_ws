#!/usr/bin/env python3
"""End-to-end test of the REAL lowcmd profile in the simulator. Run with a freshly started simulator (scripts/run_sim.sh) inside a g1 SIM shell:
    python3 scripts/tools/g1_lowcmd_test.py
Starts the bridge (docker/run_bridge_lowcmd.sh live/dry) and MoveIt (real.launch.py zenoh:=false) itself and stops them by process group."""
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


def bridge(log, mode="live"):
    diag.clear()   # a previous bridge's last IDLE must not count
    return start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", mode, *HAND], log, stdin="live\n")


def logged(log, text, timeout=20):
    t0 = time.time()
    while time.time() - t0 < timeout:
        if text in open(f"{OUT}/{log}").read():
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
n.create_subscription(LowCmd, os.environ.get("G1_CMD_TOPIC", "/lowcmd"), on_cmd, QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT))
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
    return True, r.result().result if r.result() else None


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


from unitree_hg.msg import HandCmd
dry_cmds = []
n.create_subscription(LowCmd, "/lowcmd_dryrun", lambda m: dry_cmds.append(m), QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT))
try:
    start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat.log")   # the bridge needs it to engage
    print("== startup while another source is writing /lowcmd")
    fp = n.create_publisher(LowCmd, "/lowcmd", 1)
    tm = n.create_timer(0.01, lambda: fp.publish(LowCmd()))
    spin(1.0)
    x = bridge("lc_refuse.log")
    check("live: refuses to start on foreign messages", wait_exit(x, 10) == 2, f"(exit {x.poll()})")
    d = bridge("lc_dry.log", "dry")
    check("dry: starts anyway (IDLE)", wait_state("IDLE"))
    check("dry: logs that live mode would refuse", logged("lc_dry.log", "LIVE mode WOULD REFUSE"))
    spin(0.5)
    check("dry: engage works", call(engage_c).success and wait_state("ACTIVE", 8))
    send(LJ, [(0.0, [js[j] for j in LJ]), (2.0, [js[j] + (0.2 if j == "left_elbow_joint" else 0) for j in LJ])])
    spin(0.5)
    ours = [c for c in cmds if c[4] != 0]   # the fake onboard writer sends all-zero messages (mode_machine 0); the bridge sends 5
    check("dry: /lowcmd_dryrun published, nothing from the bridge on /lowcmd", len(dry_cmds) > 500 and not ours, f"({len(dry_cmds)} dry, {len(ours)} from the bridge, {len(cmds)} from the fake writer)")
    check("dry: /lowcmd publisher count unchanged (only the dummy)", n.count_publishers("/lowcmd") == 1, f"({n.count_publishers('/lowcmd')})")
    stop(d); tm.cancel(); spin(1.5)
    print("== startup with an idle (silent) foreign publisher endpoint")
    cmds.clear()
    x = bridge("lc_idle_endpoint.log")
    t0 = time.time()
    check("live: starts when /lowcmd is silent although an endpoint exists", logged("lc_idle_endpoint.log", "startup check passed") and x.poll() is None)
    check("still publishes nothing without engage", len(cmds) == 0)
    stop(x); n.destroy_publisher(fp); spin(1.5)

    print("== live: engage, gains ramp, checks")
    b = bridge("lc_bridge.log")
    check("bridge reaches IDLE", wait_state("IDLE"))
    spin(3.5)
    check("nothing published before engage", len(cmds) == 0)
    check("no /dex3 command publishers", n.count_publishers("/dex3/left/cmd") + n.count_publishers("/dex3/right/cmd") == 0)
    ok, _ = send(LJ, [(1.0, [js[j] for j in LJ])])
    check("trajectory rejected before engage", not ok)
    cmds.clear(); engage_ok("live")
    spin(0.3)
    first, last = cmds[0], cmds[-1]
    print(f"    first message: arm kp {first[3][15][0]:.3f} kd {first[3][15][1]:.2f}; full: kp {[round(g[0]) for g in last[3]]}")
    check("gains ramp 0 -> profile", first[3][15][0] < 0.5 and last[3][15][0] == 40.0 and last[3][3][0] == 100.0 and last[3][12][0] == 60.0)
    check("mode_machine copied from /lowstate in every message", {c[4] for c in cmds} == {5}, f"({ {c[4] for c in cmds} })")
    legs0 = cmds[0][2][:15]
    ok, _ = send(LJ, [(1.0, [js[j] + (0.08 if j == "left_elbow_joint" else 0) for j in LJ])])
    check("first point 0.08 rad off is rejected", not ok)
    q = [js[j] for j in LJ]; tgt = list(q); tgt[3] += -0.8 if q[3] > 0 else 0.8
    cmds.clear(); t0 = time.time()
    ok, res = send(LJ, [(0.0, q), (0.4, tgt)])
    v, dt = velocity(cmds), time.time() - t0
    check("velocity cap", ok and v <= 0.51 and dt > 1.5, f"(max {v:.3f} rad/s, {dt:.2f} s, '{res.error_string}')")
    for k, dur in enumerate((0.37, 0.4, 0.43, 0.5, 0.71)):   # capped paths must reach their end at any phase of the control cycle
        here = [js[j] for j in LJ]; there = list(here); there[3] += -0.3 if here[3] > 0 else 0.3
        ok, res = send(LJ, [(0.0, here), (dur / 4, there)])
        check(f"capped trajectory {k + 1} finishes", ok and res is not None and res.error_code == 0, f"('{res.error_string if res else 'no result in 30 s'}')")
        spin(0.5)
    print("== single-joint script")
    r = start(["python3", f"{WS}/scripts/tools/g1_single_joint_move.py", "--yes"], "lc_single.log")
    wait_exit(r, 40)
    print("    " + "\n    ".join(open(f"{OUT}/lc_single.log").read().strip().splitlines()[-3:]))
    check("single-joint move", r.poll() == 0 and "goal succeeded" in open(f"{OUT}/lc_single.log").read())

    print("== roll both shoulders out (hands rest on the hips after hanging limp)")
    for joint, deg in (("left_shoulder_roll_joint", "10"), ("right_shoulder_roll_joint", "-10")):
        r = start(["python3", f"{WS}/scripts/tools/g1_single_joint_move.py", "--yes", "--stay", "--joint", joint, "--deg", deg], "lc_roll.log")
        wait_exit(r, 40)
        check(f"{joint} {deg} deg", r.poll() == 0)
    print("== MoveIt (real.launch.py) arm tests")
    mg = start(["ros2", "launch", "g1_moveit_config", "real.launch.py", "zenoh:=false", "use_rviz:=False"], "lc_moveit.log")
    cmds.clear()
    r = start(["python3", f"{WS}/scripts/tools/g1_moveit_test.py", "--arms-only"], "lc_moveit_test.log")
    t0 = time.time()
    while r.poll() is None and time.time() - t0 < 400:
        spin(0.2)
    print("\n".join("    " + l[:150] for l in open(f"{OUT}/lc_moveit_test.log").read().splitlines() if any(k in l for k in ("FAIL", "RESULT", "tip", "final", "->"))))
    check("g1_moveit_test.py --arms-only", r.poll() == 0)
    check("command velocity during MoveIt <= 0.5 rad/s", velocity(cmds) <= 0.51, f"(max {velocity(cmds):.3f})")
    check("legs + waist command never changed", max(abs(c[2][i] - legs0[i]) for c in cmds for i in range(15)) < 1e-6)
    stop(mg)

    print("== normal release")
    send(LJ, [(0.0, [js[j] for j in LJ]), (1.5, [js[j] + (0.3 if j == "left_shoulder_pitch_joint" else 0) for j in LJ])])
    hist.clear(); cmds.clear(); spin(1.0); t0 = time.time()   # include moving messages in the per-cycle check
    call(release_c)
    check("released to IDLE", wait_state("IDLE", 20), f"after {time.time() - t0:.2f} s")
    spin(0.3)
    check("ends with damping: kp 0, kd 8 arms / 1 legs+waist, tau 0, 29 motors, >= 0.5 s", damping(cmds[-1]) and damp_span() >= 0.5, f"({damp_span():.2f} s)")
    live = [c for c in cmds if not damping(c)]
    step = max(max(abs(a - b) for a, b in zip(x[2], y[2])) for x, y in zip(live, live[1:]))
    check("per joint per message step <= 0.001 rad", 0.0005 < step <= 0.001001, f"(max {step:.6f})")
    full = max(c[3][15][0] for c in cmds)
    ramp = [c for c in cmds if 0.0 < c[3][15][0] < full - 1e-3]
    check("kp ramps down over ~3 s before damping", ramp and 2.6 <= ramp[-1][0] - ramp[0][0] <= 3.4 and max(a[3][15][0] - b[3][15][0] for a, b in zip(ramp, ramp[1:])) < 0.2 * full,
          f"({(ramp[-1][0] - ramp[0][0]) if ramp else 0:.2f} s)")
    check("returned (RETURNING) before damping", any(s == "RETURNING" for _, s, _ in hist) and velocity(cmds) <= 0.51)
    k = len(cmds); spin(1.0)
    check("publishing stopped after damping", len(cmds) == k)

    print("== stale /lowstate")
    engage_ok("stale")
    sim = int([l.split("=")[1] for l in open(f"{WS}/.run/sim.pid") if l.startswith("pid=")][0])
    hist.clear(); cmds.clear(); os.kill(sim, signal.SIGSTOP); t0 = time.time()
    try:
        spin(1.8)
    finally:
        os.kill(sim, signal.SIGCONT)
    first = next((h[0] - t0 for h in hist if h[1] == "DAMPING"), None)
    check("DAMPING on stale lowstate, no return move", first is not None and not any(s == "RETURNING" for _, s, _ in hist) and damp_span() >= 0.5,
          f"({first if first is None else round(first * 1000)} ms after the pause, damping {damp_span():.2f} s)")
    check("IDLE", wait_state("IDLE", 5))

    print("== Ctrl-C twice while engaged")
    engage_ok("sigint2")
    send(LJ, [(0.0, [js[j] for j in LJ]), (1.5, [js[j] + (0.3 if j == "left_shoulder_pitch_joint" else 0) for j in LJ])])
    cmds.clear(); os.killpg(b.pid, signal.SIGINT); spin(0.1); os.killpg(b.pid, signal.SIGINT)
    check("exits after damping", wait_exit(b) == 0 and damping(cmds[-1]) and damp_span() >= 0.5, f"(exit {b.poll()}, damping {damp_span():.2f} s)")

    for label, kind in (("single Ctrl-C", "sigint"), ("foreign message", "msg")):
        print(f"== {label} while engaged")
        b = bridge(f"lc_{kind}.log")
        wait_state("IDLE"); spin(3.5); engage_ok(kind)
        send(LJ, [(0.0, [js[j] for j in LJ]), (1.5, [js[j] + (0.2 if j == "left_elbow_joint" else 0) for j in LJ])])
        cmds.clear(); fp = None; t0 = time.time()
        if kind == "sigint":
            os.killpg(b.pid, signal.SIGINT)
        else:
            fp = n.create_publisher(LowCmd, "/lowcmd", 1)
            if kind == "msg":
                spin(0.02); fp.publish(LowCmd())
        code = wait_exit(b)
        ours = [c for c in cmds if c[4] == 5]
        want = 0 if kind == "sigint" else 2
        check(f"{label}: damping then exit {want}", code == want and ours and damping(ours[-1]) and ours[-1][0] - next(c[0] for c in ours if damping(c)) >= 0.5,
              f"(exit {code} after {time.time() - t0:.2f} s)")
        if fp:
            n.destroy_publisher(fp)
        spin(1.0)
finally:
    for p in procs:
        stop(p)
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
