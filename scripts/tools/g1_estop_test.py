#!/usr/bin/env python3
"""Remote e-stop (L2+B in /lowstate.wireless_remote) with a FAKE robot, in every output mode that commands motors.
Inside a g1 SIM shell with NO simulator, laptop launch or zenoh running:   python3 scripts/tools/g1_estop_test.py"""
import os, signal, subprocess, sys, tempfile, threading, time
import rclpy, yaml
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
HANDS = ["-p", "hand_state_topic_left:=/lf/dex3/left/state", "-p", "hand_state_topic_right:=/lf/dex3/right/state"]
LJ = [f"left_{j}_joint" for j in "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()]
L2, B = (2, 0x20), (3, 0x02)
procs, fails = [], []


def start(cmd, log, stdin=None):
    p = subprocess.Popen(cmd, stdout=open(f"{OUT}/{log}", "w"), stderr=subprocess.STDOUT, start_new_session=True,
                         stdin=subprocess.PIPE if stdin else subprocess.DEVNULL, env=dict(os.environ, PYTHONUNBUFFERED="1"))
    if stdin:
        p.stdin.write(stdin.encode()); p.stdin.close()
    p.log = f"{OUT}/{log}"
    procs.append(p)
    return p


def stop(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    return p.poll()


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


q = [0.0] * 29
q[18] = q[25] = 0.5
remote = {"held": [], "queue": [], "gap_until": 0.0}    # held: keys in every sample; queue: keys per single sample; gap: no /lowstate at all
cmds = []
rclpy.init()
robot = rclpy.create_node("g1_fake_robot")
n = rclpy.create_node("g1_estop_test")
sp = robot.create_publisher(LowState, "/lowstate", 10)
hp = [robot.create_publisher(HandState, f"/lf/dex3/{s}/state", 10) for s in ("left", "right")]


def tick():
    if time.time() < remote["gap_until"]:
        return
    s = LowState(); s.mode_machine = 5; s.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
    for i in range(29):
        s.motor_state[i].q = float(q[i])
    r = [0] * 40
    for byte, mask in (remote["queue"].pop(0) if remote["queue"] else remote["held"]):
        r[byte] |= mask
    s.wireless_remote = r
    sp.publish(s)
    h = HandState(); h.motor_state = [MotorState() for _ in range(7)]
    for p in hp:
        p.publish(h)


def on_cmd(topic):
    def cb(m):
        c = m.motor_cmd
        cmds.append((time.time(), topic, [c[i].q for i in range(29)], [c[i].kp for i in range(29)], [c[i].kd for i in range(29)], [c[i].tau for i in range(29)]))
        if topic != "/lowcmd_dryrun":
            for i in range(29):
                if c[i].kp > 0:
                    q[i] = c[i].q
    return cb


for t in ("/lowcmd", "/lowcmd_dryrun", "/arm_sdk"):
    robot.create_subscription(LowCmd, t, on_cmd(t), 100)
robot.create_timer(0.002, tick)
ex = SingleThreadedExecutor(); ex.add_node(robot)
alive = [True]
th = threading.Thread(target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: alive[0], False)], daemon=True)
th.start()

diag = {}
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 50)
left = ActionClient(n, FJT, "/left_arm_controller/follow_joint_trajectory")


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


def goal(delta, seconds):
    left.wait_for_server(10)
    g = FJT.Goal(); g.trajectory.joint_names = LJ
    here = [q[15 + k] for k in range(7)]
    for t, v in ((0.0, here), (seconds, [x + (delta if k == 3 else 0) for k, x in enumerate(here)])):
        p = JointTrajectoryPoint(positions=v); p.time_from_start.sec = int(t); p.time_from_start.nanosec = int((t % 1) * 1e9); g.trajectory.points.append(p)
    f = left.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    return f.result()


def bridge(kind, log):
    remote["held"], remote["queue"] = [], []
    wait(lambda: n.count_publishers("/lowcmd") == 0 and n.count_publishers("/arm_sdk") == 0, 10)
    diag.clear(); cmds.clear()
    if kind in ("live", "dry"):
        p = start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", kind, *HANDS], log, stdin="live\n" if kind == "live" else None)
    elif kind == "arm_sdk":
        p = start(["bash", f"{WS}/docker/run_bridge_armsdk.sh", "live", *HANDS], log, stdin="live\n")
    else:   # sim profile: not managed, publishes at once
        urdf = open(f"{WS}/install/g1_description/share/g1_description/urdf/g1_29dof_with_hand.urdf").read()
        f = tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False)
        yaml.safe_dump({"/**": {"ros__parameters": {"robot_description": urdf, "output_mode": "lowcmd", "lowcmd_profile": "sim", "hands_enabled": False,
                                                    "hand_state_source": "topic"}}}, f); f.close()
        p = start([f"{WS}/install/g1_arm_bridge/lib/g1_arm_bridge/g1_arm_bridge", "--ros-args", "--params-file", f.name, *HANDS], log)
    ready = (lambda: len(cmds) > 100) if kind == "sim" else (lambda: "publisher" in open(p.log).read() and "created" in open(p.log).read() and "heartbeat_age_s" in diag)
    check(f"{kind}: bridge up", wait(ready, 30))
    spin(1.0)
    return p


def stopped_checks(label, topic, legs=True):
    t0 = time.time()
    first = next((i for i, c in enumerate(cmds) if all(k == 0 for k in c[3][15:29])  and c[0] > label[1]), None)
    spin(2.0)
    d = cmds[first:] if first is not None else []
    check(f"{label[0]}: damping within 0.1 s of the press", bool(d) and d[0][0] - label[1] < 0.1, f"({(d[0][0] - label[1]) * 1000 if d else -1:.0f} ms)")
    lo = 0 if legs else 12
    good = all(c[1] == topic and all(k == 0 for k in c[3][lo:29]) and all(t == 0 for t in c[5][lo:29]) and all(abs(v - 8) < 1e-6 for v in c[4][15:29])
               and all(abs(v - 1) < 1e-6 for v in c[4][lo:15]) for c in d)
    check(f"{label[0]}: only damping after the stop (kp 0, tau 0, kd 8 arms / 1 legs+waist)", bool(d) and good, f"({len(d)} msgs)")
    check(f"{label[0]}: silent after about 1 s", bool(d) and 0.85 <= d[-1][0] - d[0][0] <= 1.2 and time.time() - d[-1][0] > 0.5, f"({d[-1][0] - d[0][0] if d else 0:.2f} s)")


def press(label):
    t = time.time()
    remote["held"] = [L2, B]
    return (label, t)


try:
    heart = start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat.log")
    print("== live, real profile")
    b = bridge("live", "live.log")
    check("engage", call("engage").success and wait(lambda: diag.get("state") == "ACTIVE", 8))
    for name, held in (("L2 alone", [L2]), ("B alone", [B]), ("all other buttons", [(2, 0xDF), (3, 0xFD)])):
        remote["held"] = held; spin(0.5)
        check(f"{name}: no stop", diag["state"] == "ACTIVE")
    remote["held"] = []; spin(2.0)
    check("all-zero remote data: no stop, reported as not seen", diag["state"] == "ACTIVE" and diag.get("remote_data") == "false")
    remote["queue"] = [[L2, B]]; spin(0.5)
    check("L2+B on ONE sample: no stop", diag["state"] == "ACTIVE")
    remote["queue"] = [[L2, B], [], [L2, B], []]; spin(0.5)
    check("two single samples, not consecutive: no stop", diag["state"] == "ACTIVE")
    remote["queue"] = [[L2, B]]; spin(0.3)
    remote["gap_until"] = time.time() + 0.3; remote["queue"] = [[L2, B]]; spin(1.0)
    check("one sample, stale gap, one sample: no L2+B stop (the gap itself faults to damping)", diag["state"] != "STOPPED", f"({diag['state']})")
    check("engage again after the gap", wait(lambda: diag.get("state") == "IDLE", 5) and call("engage").success and wait(lambda: diag.get("state") == "ACTIVE", 8))
    h = goal(0.8, 3.0); spin(0.8)
    r = h.get_result_async()
    mark = press("mid-motion")
    check("STOPPED", wait(lambda: diag.get("state") == "STOPPED", 3))
    stopped_checks(mark, "/lowcmd")
    rclpy.spin_until_future_complete(n, r, timeout_sec=5)
    check("goal aborted with the reason", r.done() and "remote e-stop" in r.result().result.error_string)
    remote["held"] = []; spin(0.5)
    k = len(cmds)
    e = call("engage")
    check("engage refused", not e.success and "restart the bridge" in e.message, f"('{e.message}')")
    rel = call("release")
    check("release refused", not rel.success and "STOPPED" in rel.message)
    check("new goal rejected", not goal(0.1, 1.0).accepted)
    spin(1.0)
    check("stays STOPPED and silent after the buttons are released", diag["state"] == "STOPPED" and len(cmds) == k)
    check("Ctrl-C exits without publishing", stop(b) == 0 and (spin(0.5) or len(cmds) == k))
    check("log says REMOTE E-STOP", "REMOTE E-STOP" in open(b.log).read())

    print("== live, released (IDLE)")
    b = bridge("live", "idle.log")
    mark = press("idle")
    check("STOPPED from IDLE", wait(lambda: diag.get("state") == "STOPPED", 3))
    stopped_checks(mark, "/lowcmd")
    stop(b)

    print("== live, during the safe return")
    b = bridge("live", "returning.log")
    check("engage", call("engage").success and wait(lambda: diag.get("state") == "ACTIVE", 8))
    h = goal(-0.8, 3.0); rclpy.spin_until_future_complete(n, h.get_result_async(), timeout_sec=15)
    call("release")
    check("RETURNING", wait(lambda: diag.get("state") == "RETURNING", 3))
    spin(0.3)
    mark = press("returning")
    check("STOPPED during the return", wait(lambda: diag.get("state") == "STOPPED", 3))
    stopped_checks(mark, "/lowcmd")
    stop(b)

    print("== live, link lost")
    b = bridge("live", "linklost.log")
    check("engage", call("engage").success and wait(lambda: diag.get("state") == "ACTIVE", 8))
    stop(heart)
    check("LINK_LOST", wait(lambda: diag.get("state") == "LINK_LOST", 5))
    mark = press("link lost")
    check("STOPPED from LINK_LOST", wait(lambda: diag.get("state") == "STOPPED", 3))
    stopped_checks(mark, "/lowcmd")
    stop(b)
    heart = start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat2.log"); spin(2.0)

    print("== dry run")
    b = bridge("dry", "dry.log")
    check("engage", call("engage").success and wait(lambda: diag.get("state") == "ACTIVE", 8))
    mark = press("dry")
    check("STOPPED in dry run", wait(lambda: diag.get("state") == "STOPPED", 3))
    stopped_checks(mark, "/lowcmd_dryrun")
    check("nothing on /lowcmd", not any(c[1] == "/lowcmd" for c in cmds))
    stop(b)

    print("== arm_sdk")
    b = bridge("arm_sdk", "armsdk.log")
    check("engage", call("engage").success and wait(lambda: diag.get("state") == "ACTIVE", 12))
    mark = press("arm_sdk")
    check("STOPPED", wait(lambda: diag.get("state") == "STOPPED", 3))
    stopped_checks(mark, "/arm_sdk", legs=False)
    stop(b)

    print("== sim profile (not managed)")
    b = bridge("sim", "simprofile.log")
    mark = press("sim profile")
    spin(0.2)
    stopped_checks(mark, "/lowcmd")
    stop(b)
finally:
    for p in reversed(procs):
        stop(p)
    alive[0] = False
    th.join(2); rclpy.shutdown()
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
