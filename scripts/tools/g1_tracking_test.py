#!/usr/bin/env python3
"""Tracking-error abort and arm damping kd, with a FAKE robot (publishes /lowstate, follows /lowcmd; joints can be blocked or pushed).
Inside a g1 SIM shell with NO simulator, no laptop launch and no zenoh running:   python3 scripts/tools/g1_tracking_test.py"""
import os, signal, subprocess, sys, threading, time
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory as FJT
from diagnostic_msgs.msg import DiagnosticArray
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from unitree_hg.msg import LowCmd, LowState, HandState

WS = os.environ["G1_WS"]
assert os.environ.get("G1_MODE") == "sim", "simulator shell only"
OUT = os.environ.get("G1_TEST_OUT", "/tmp")
HANDS = ["-p", "hand_state_topic_left:=/lf/dex3/left/state", "-p", "hand_state_topic_right:=/lf/dex3/right/state"]
LJ = [f"left_{j}_joint" for j in "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()]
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


# ---- fake robot: perfect position follower, except blocked joints (frozen) and pushed joints (offset)
q = [0.0] * 29
q[18] = q[25] = 0.5
blocked, push, cmds = set(), {}, []
rclpy.init()
robot = rclpy.create_node("g1_fake_robot")
n = rclpy.create_node("g1_tracking_test")
assert robot.count_publishers("/lowstate") == 0 and robot.count_publishers("/lowcmd") == 0, "something else is running on this domain"
sp = robot.create_publisher(LowState, "/lowstate", 10)
hp = [robot.create_publisher(HandState, f"/lf/dex3/{s}/state", 10) for s in ("left", "right")]


def on_cmd(m):
    c = m.motor_cmd
    cmds.append((time.time(), [c[i].q for i in range(29)], [c[i].kp for i in range(29)], [c[i].kd for i in range(29)]))
    for i in range(29):
        if i not in blocked and c[i].kp > 0:
            q[i] = c[i].q


def tick():
    s = LowState(); s.mode_machine = 5; s.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
    for i in range(29):
        s.motor_state[i].q = float(q[i] + push.get(i, 0.0))
    sp.publish(s)
    h = HandState()
    from unitree_hg.msg import MotorState
    h.motor_state = [MotorState() for _ in range(7)]
    for p in hp:
        p.publish(h)


robot.create_subscription(LowCmd, "/lowcmd", on_cmd, 100)
robot.create_timer(0.002, tick)
ex = SingleThreadedExecutor(); ex.add_node(robot)
alive = [True]
th = threading.Thread(target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: alive[0], False)], daemon=True)
th.start()

diag, hist = {}, []
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: (diag.update({v.key: v.value for v in m.status[0].values}), hist.append((time.time(), diag["state"]))), 50)
left = ActionClient(n, FJT, "/left_arm_controller/follow_joint_trajectory")


def spin(s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.01)


def wait_state(s, timeout=15):
    end = time.time() + timeout
    while time.time() < end:
        spin(0.02)
        if diag.get("state") == s:
            return True
    return False


def call(name):
    c = n.create_client(Trigger, f"/g1_arm_bridge/{name}")
    c.wait_for_service(10)
    f = c.call_async(Trigger.Request()); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    return f.result()


def goal(joint, delta, seconds=3.0):
    left.wait_for_server(10)
    g = FJT.Goal(); g.trajectory.joint_names = LJ
    here = [q[15 + k] + push.get(15 + k, 0.0) for k in range(7)]
    for t, v in ((0.0, here), (seconds, [x + (delta if k == joint else 0) for k, x in enumerate(here)])):
        p = JointTrajectoryPoint(positions=v); p.time_from_start.sec = int(t); p.time_from_start.nanosec = int((t % 1) * 1e9); g.trajectory.points.append(p)
    f = left.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    return f.result()


def result(h):
    r = h.get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=20)
    return r.result()


def set_param(v):
    p = start(["ros2", "param", "set", "/g1_arm_bridge", "tracking_error_limit", v], "param.log")
    p.wait(30)
    return open(p.log).read()


try:
    b = start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", "live", *HANDS], "bridge.log", stdin="live\n")
    start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat.log")
    check("IDLE", wait_state("IDLE", 30))
    end = time.time() + 20
    while "startup check passed" not in open(b.log).read() and time.time() < end:
        spin(0.2)
    spin(1.0)
    check("engage", call("engage").success and wait_state("ACTIVE", 8))
    h = goal(3, 0.5)
    r = result(h)
    check("free motion succeeds, no abort", r.status == GoalStatus.STATUS_SUCCEEDED and diag["state"] == "ACTIVE", f"('{r.result.error_string}')")

    print("== short and sub-threshold disturbances")
    push[18] = 0.4; time.sleep(0.1); push.clear(); spin(0.5)
    check("0.4 rad for 0.1 s: no abort", diag["state"] == "ACTIVE")
    push[18] = 0.2; spin(1.0); push.clear(); spin(0.5)
    check("0.2 rad held 1 s: no abort", diag["state"] == "ACTIVE")

    print("== blocked elbow during a motion")
    blocked.add(18); cmds.clear(); hist.clear(); t0 = time.time()
    h = goal(3, -0.8, 2.0)
    ok = wait_state("TRACKING_ABORT", 5); dt = time.time() - t0
    check("TRACKING_ABORT about 0.7 s after the start", ok and 0.55 <= dt <= 1.3, f"({dt:.2f} s)")
    r = result(h)
    check("goal aborted with the reason", r.status == GoalStatus.STATUS_ABORTED and "tracking error on left_elbow" in r.result.error_string, f"('{r.result.error_string}')")
    spin(1.5)
    check("left command = measured pose", max(abs(cmds[-1][1][15 + k] - q[15 + k]) for k in range(7)) < 1e-3, f"(elbow cmd {cmds[-1][1][18]:.3f}, measured {q[18]:.3f})")
    check("right command unchanged", max(abs(c[1][i] - cmds[0][1][i]) for c in cmds for i in range(22, 29)) < 1e-9)
    check("per message step <= 0.001 rad", max(abs(a - b) for x, y in zip(cmds, cmds[1:]) for a, b in zip(x[1], y[1])) <= 0.001001)
    check("gains stay full", cmds[-1][2][18] == 40.0)
    h = goal(3, 0.1)
    check("new goal rejected", not h.accepted)
    blocked.clear()
    check("engage resumes", call("engage").success and wait_state("ACTIVE", 5))
    r = result(goal(3, 0.2))
    check("motion works again", r.status == GoalStatus.STATUS_SUCCEEDED, f"('{r.result.error_string}')")

    print("== pushed while holding still")
    blocked.add(22); q[22] += 0.4; pushed = q[22]; ok = wait_state("TRACKING_ABORT", 3); spin(1.5)
    check("right arm pushed: abort, right command follows", ok and abs(cmds[-1][1][22] - pushed) < 1e-3, f"(cmd {cmds[-1][1][22]:.3f}, pushed to {pushed:.3f})")
    blocked.clear(); check("engage resumes", call("engage").success and wait_state("ACTIVE", 5))
    spin(0.5)
    check("stays ACTIVE once free", diag["state"] == "ACTIVE", f"({diag['state']})")

    print("== limit at runtime")
    check("0.15 accepted", "successful" in set_param("0.15"))
    check("1.0 refused", "failed" in set_param("1.0").lower())
    push[18] = 0.2
    check("0.2 rad now aborts", wait_state("TRACKING_ABORT", 3))
    push.clear(); spin(0.5); call("engage"); wait_state("ACTIVE", 5)

    print("== blocked during release")
    result(goal(3, 0.5, 2.0)); blocked.add(18)
    call("release")
    check("abort while RETURNING", wait_state("TRACKING_ABORT", 5))
    blocked.clear(); cmds.clear()
    check("release again -> IDLE", call("release").success and wait_state("IDLE", 20))
    d = cmds[-1]
    check("damping: kp 0 everywhere, kd 8 on arm joints, 1 on legs and waist", all(k == 0 for k in d[2]) and all(abs(v - 8.0) < 1e-6 for v in d[3][15:29]) and all(abs(v - 1.0) < 1e-6 for v in d[3][:15]))
finally:
    for p in reversed(procs):
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try:
                p.wait(10)
            except subprocess.TimeoutExpired:
                os.killpg(p.pid, signal.SIGKILL)
    alive[0] = False
    th.join(2); rclpy.shutdown()
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
