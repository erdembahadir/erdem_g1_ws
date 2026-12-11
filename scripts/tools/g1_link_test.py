#!/usr/bin/env python3
"""Link-loss watchdog and Orin-local stop in the simulator. Needs a freshly started simulator (scripts/run_sim.sh), inside a g1 SIM shell:
    python3 scripts/tools/g1_link_test.py
Domain 0 plays the Orin (bridge), domain 7 the laptop (heartbeat), joined by the two authenticated zenoh test bridges."""
import os, signal, subprocess, sys, time
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy
from control_msgs.action import FollowJointTrajectory as FJT
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from unitree_hg.msg import LowCmd, LowState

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
    return start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", mode, *HAND], log, stdin="live\n")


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


meas = []
n.create_subscription(LowState, "/lowstate", lambda m: meas.__setitem__(slice(None), [m.motor_state[i].q for i in range(29)]), 1)
HB = f"{WS}/scripts/tools/g1_heartbeat.py"


def heartbeat(domain=0):
    return start(["env", f"ROS_DOMAIN_ID={domain}", "python3", HB], f"link_hb{domain}.log")


def zenoh(role):
    return start(["bash", f"{WS}/scripts/run_zenoh_laptop.sh", role], f"link_z{role}.log")


def kill(p, sig=signal.SIGKILL):
    os.killpg(p.pid, sig)
    if sig == signal.SIGKILL:
        p.wait(5)


def goal(delta, seconds=1.0, wait=True):
    spin(0.2)
    q = [js[j] for j in LJ]
    return send(LJ, [(0.0, q), (seconds, [v + (delta if k == 3 else 0) for k, v in enumerate(q)])], wait)


def lost(label, action):
    """Run `action` that cuts the heartbeat while a long trajectory runs; check detection, abort, hold."""
    spin(0.5)
    q = [js[j] for j in LJ]
    g = FJT.Goal(); g.trajectory.joint_names = LJ
    for t, v in ((0, q), (8, [x + ((-0.8 if q[3] > 0.5 else 0.8) if k == 3 else 0) for k, x in enumerate(q)])):
        pt = JointTrajectoryPoint(positions=v); pt.time_from_start.sec = t; g.trajectory.points.append(pt)
    f = left.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    h = f.result()
    check(f"{label}: long goal accepted", h.accepted)
    result = h.get_result_async()
    spin(1.5)
    before = list(cmds[-1][2])
    cmds.clear(); t0 = time.time(); action()
    ok = wait_state("LINK_LOST", 4)
    dt, at_loss = time.time() - t0, list(meas)
    check(f"{label}: LINK_LOST about 1 s after the cut", ok and 0.8 <= dt <= 1.5, f"({dt:.2f} s)")
    rclpy.spin_until_future_complete(n, result, timeout_sec=5)
    check(f"{label}: active trajectory aborted", result.done() and "heartbeat" in result.result().result.error_string)
    spin(1.0); cmds.clear(); spin(1.5)
    err = max(abs(cmds[-1][2][i] - at_loss[i]) for i in range(15, 22))   # the left arm was moving
    idle = max(abs(c[2][i] - before[i]) for c in cmds for i in range(22, 29))
    drift = max(abs(c[2][i] - cmds[0][2][i]) for c in cmds for i in range(29))
    check(f"{label}: holds the pose measured at the loss, still publishing at full gain", err < 0.03 and drift < 1e-6 and cmds[-1][1] == 40.0,
          f"(diff {err:.4f} rad, drift {drift:.6f})")
    check(f"{label}: command of the idle arm unchanged", idle < 1e-6, f"({idle:.6f} rad)")
    check(f"{label}: new goal rejected", not goal(0.05, wait=False)[0])


def resume(label):
    t0 = time.time(); spin(0.5)   # a restarted zenoh bridge needs some seconds to route the heartbeat again
    while not 0 <= float(diag["heartbeat_age_s"]) < 0.5 and time.time() - t0 < 30:
        spin(0.1)
    back = time.time() - t0
    spin(1.5)
    check(f"{label}: heartbeat back, still LINK_LOST", diag["state"] == "LINK_LOST" and 0 <= float(diag["heartbeat_age_s"]) < 0.5,
          f"(state {diag['state']}, back after another {back:.1f} s)")
    check(f"{label}: goal still rejected", not goal(0.05, wait=False)[0])
    r = call(engage_c)
    check(f"{label}: engage re-activates", r.success and wait_state("ACTIVE", 3), r.message)
    ok, res = goal(0.05)
    check(f"{label}: goal works again", ok and res.error_code == 0, res.error_string if ok else "")


def local_stop():
    return subprocess.run(["bash", f"{WS}/docker/release_bridge.sh"], env=dict(os.environ, G1_SKIP_ENV="1"), capture_output=True, text=True, timeout=30)


try:
    assert n.count_publishers("/lowcmd") == 0, "something else is publishing /lowcmd"
    b = bridge("link_bridge.log")
    check("bridge reaches IDLE", wait_state("IDLE"))
    spin(3.5)
    print("== no heartbeat")
    r = call(engage_c)
    check("engage refused without heartbeat", not r.success and "heartbeat" in r.message, r.message)

    print("== heartbeat process killed (local)")
    hb = heartbeat(); spin(1.5); engage_ok("local")
    lost("hb killed", lambda: kill(hb))
    r = call(engage_c)
    check("engage refused while the heartbeat is missing", not r.success and diag["state"] == "LINK_LOST", r.message)
    hb = heartbeat(); resume("hb back")
    kill(hb); wait_state("LINK_LOST", 4)

    print("== through zenoh")
    zo = zenoh("--test-orin"); spin(3); zl = zenoh("--test-laptop"); spin(3)
    hb = heartbeat(7); spin(3.0)
    check("heartbeat crosses zenoh", float(diag["heartbeat_age_s"]) < 0.5, f"(age {diag['heartbeat_age_s']} s)")
    check("re-engaged", call(engage_c).success and wait_state("ACTIVE", 3))
    spin(10.0)
    check("10 s stable through zenoh", diag["state"] == "ACTIVE")
    lost("laptop zenoh killed", lambda: kill(zl))
    zl = zenoh("--test-laptop"); resume("zenoh restarted")
    lost("laptop zenoh frozen", lambda: kill(zl, signal.SIGSTOP))
    kill(zl, signal.SIGCONT); spin(3); resume("zenoh thawed")
    lost("orin zenoh killed", lambda: kill(zo))

    print("== Orin-local stop with the link down")
    hist.clear(); cmds.clear()
    res = local_stop()
    check("release_bridge.sh succeeds", res.returncode == 0, res.stdout.strip() or res.stderr.strip()[-200:])
    check("returns, damps, IDLE", wait_state("IDLE", 20) and any(s == "RETURNING" for _, s, _ in hist) and damping(cmds[-1]) and damp_span() >= 0.5)
    stop(hb); stop(zl)

    print("== local stop while ACTIVE, then Ctrl-C while LINK_LOST")
    hb = heartbeat(); spin(1.5); engage_ok("again")
    res = local_stop()
    check("release_bridge.sh from ACTIVE", res.returncode == 0 and wait_state("IDLE", 20))
    engage_ok("sigint"); kill(hb); check("LINK_LOST", wait_state("LINK_LOST", 4))
    cmds.clear(); os.killpg(b.pid, signal.SIGINT)
    check("Ctrl-C: return, damping, exit 0", wait_exit(b) == 0 and cmds and damping(cmds[-1]) and damp_span() >= 0.5, f"(exit {b.poll()})")
    spin(1.0)
    res = local_stop()
    check("release_bridge.sh reports failure without a bridge", res.returncode == 1)
finally:
    for p in procs:
        stop(p)
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
