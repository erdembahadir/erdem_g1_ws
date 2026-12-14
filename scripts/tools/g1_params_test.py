#!/usr/bin/env python3
"""The bridge's runtime parameter whitelist, with a FAKE robot: locally (set_parameters / set_parameters_atomically) and through the authenticated
zenoh test bridges (domain 7 = laptop). Only gravity_comp_scale [0,1], default_goal_tolerance [0.03,0.2] and tracking_error_limit [0.1,0.3] may change;
everything else must be refused, with a log line, and keep its value.
Inside a g1 SIM shell with NO simulator, laptop launch or zenoh running:   python3 scripts/tools/g1_params_test.py"""
import os, signal, subprocess, sys, threading, time
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory as FJT
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.msg import Parameter, ParameterValue
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters, SetParametersAtomically
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from unitree_hg.msg import LowCmd, LowState, HandState, MotorState

WS = os.environ["G1_WS"]
assert os.environ.get("G1_MODE") == "sim", "simulator shell only"
OUT = os.environ.get("G1_TEST_OUT", "/tmp")
HANDS = ["-p", "hand_state_topic_left:=/lf/dex3/left/state", "-p", "hand_state_topic_right:=/lf/dex3/right/state"]
LJ = [f"left_{j}_joint" for j in "shoulder_pitch shoulder_roll shoulder_yaw elbow wrist_roll wrist_pitch wrist_yaw".split()]
ALLOWED = {"gravity_comp_scale": (0.0, 1.0), "default_goal_tolerance": (0.03, 0.2), "tracking_error_limit": (0.1, 0.3)}
procs, fails, count = [], [], [0]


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


def check(name, ok, detail="", quiet=False):
    count[0] += 1
    if not ok or not quiet:
        print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


q = [0.0] * 29
rclpy.init()
robot = rclpy.create_node("g1_fake_robot")
n = rclpy.create_node("g1_params_test")
sp = robot.create_publisher(LowState, "/lowstate", 10)
hp = [robot.create_publisher(HandState, f"/lf/dex3/{s}/state", 10) for s in ("left", "right")]


def tick():
    s = LowState(); s.mode_machine = 5; s.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
    for i in range(29):
        s.motor_state[i].q = float(q[i])
    sp.publish(s)
    h = HandState(); h.motor_state = [MotorState() for _ in range(7)]
    for p in hp:
        p.publish(h)


def on_cmd(m):
    for i in range(29):
        if m.motor_cmd[i].kp > 0:
            q[i] = m.motor_cmd[i].q


robot.create_subscription(LowCmd, "/lowcmd", on_cmd, 100)
robot.create_timer(0.002, tick)
ex = SingleThreadedExecutor(); ex.add_node(robot)
alive = [True]
th = threading.Thread(target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: alive[0], False)], daemon=True)
th.start()
diag = {}
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 50)
lap_ctx = Context(); rclpy.init(context=lap_ctx, domain_id=7)
lap = rclpy.create_node("g1_params_laptop", context=lap_ctx)
lap_ex = SingleThreadedExecutor(context=lap_ctx); lap_ex.add_node(lap)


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


def request(node, type_, name, req, timeout=10):
    c = node.create_client(type_, f"/g1_arm_bridge/{name}")
    if not c.wait_for_service(timeout):
        node.destroy_client(c); return None
    f = c.call_async(req)
    if node is n:
        rclpy.spin_until_future_complete(n, f, timeout_sec=timeout)
    else:
        lap_ex.spin_until_future_complete(f, timeout_sec=timeout)
    node.destroy_client(c)
    return f.result()


def value(v):
    p = ParameterValue()
    if v is None:
        return p   # type NOT_SET: delete
    if isinstance(v, bool):
        p.type, p.bool_value = 1, v
    elif isinstance(v, int):
        p.type, p.integer_value = 2, v
    elif isinstance(v, float):
        p.type, p.double_value = 3, v
    elif isinstance(v, str):
        p.type, p.string_value = 4, v
    else:
        p.type, p.double_array_value = 8, [float(x) for x in v]
    return p


def raw(v):
    return str(v)


def get(names):
    return dict(zip(names, (raw(v) for v in request(n, GetParameters, "get_parameters", GetParameters.Request(names=names)).values)))


bridge = None


def log_tail(since):
    time.sleep(0.15)
    return open(bridge.log).read()[since:]


def set_one(node, name, v, expect_ok, tag):
    before = get([name])[name]
    since = len(open(bridge.log).read())
    r = request(node, SetParameters, "set_parameters", SetParameters.Request(parameters=[Parameter(name=name, value=value(v))]))
    spin(0.1)
    after, log = get([name])[name], log_tail(since)
    if r is None:
        check(f"{tag}: {name} = {v!r} answered", False); return
    res = r.results[0]
    if expect_ok:
        check(f"{tag}: {name} = {v!r} accepted", res.successful and f"double_value={v}" in after, f"(reason '{res.reason}')", quiet=True)
    else:
        logged = "parameter change REJECTED" in log and name in log
        check(f"{tag}: {name} = {v!r} rejected, value kept, log line", not res.successful and after == before and logged,
              f"(successful {res.successful}, reason '{res.reason}', unchanged {after == before}, logged {logged})", quiet=True)


GOOD = [("gravity_comp_scale", 0.5), ("gravity_comp_scale", 1.0), ("gravity_comp_scale", 0.0), ("default_goal_tolerance", 0.03),
        ("default_goal_tolerance", 0.2), ("tracking_error_limit", 0.1), ("tracking_error_limit", 0.3)]
BAD = [("gravity_comp_scale", v) for v in (-0.01, 1.01, 5.0, float("nan"), float("inf"), 1, "1.0", True, None)] + \
      [("default_goal_tolerance", v) for v in (0.029, 0.201, 0.0, -1.0, float("nan"), None)] + \
      [("tracking_error_limit", v) for v in (0.099, 0.301, 0.0, 10.0, float("nan"), float("-inf"), None)]

try:
    start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat.log")
    bridge = start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", "live", *HANDS], "bridge.log", stdin="live\n")
    check("bridge up", wait(lambda: "created" in open(bridge.log).read() and "heartbeat_age_s" in diag, 30))
    names = sorted(request(n, ListParameters, "list_parameters", ListParameters.Request()).result.names)
    others = [x for x in names if x not in ALLOWED]
    print(f"      {len(names)} declared parameters, {len(others)} of them outside the whitelist")

    print("== local: allowed values")
    for name, v in GOOD:
        set_one(n, name, v, True, "local")
    print("== local: out of range / wrong type / delete")
    for name, v in BAD:
        set_one(n, name, v, False, "local")
    print("== local: every other declared parameter (its own value, and a changed one)")
    current = request(n, GetParameters, "get_parameters", GetParameters.Request(names=others)).values
    for name, p in zip(others, current):
        same = {1: p.bool_value, 2: p.integer_value, 3: p.double_value, 4: p.string_value, 8: list(p.double_array_value), 9: None}.get(p.type)
        changed = {1: not p.bool_value, 2: p.integer_value + 1, 3: p.double_value + 0.001, 4: p.string_value + "x",
                   8: [x + 0.001 for x in p.double_array_value]}.get(p.type, 1.0)
        for v in (same, changed, None):
            if v is not None or p.type != 9:
                set_one(n, name, v, False, "local")
    print("== local: names that are not parameters")
    for name in ("body_kp_typo", "kp", "gravity_comp_scale ", "robot_description_semantic"):
        since = len(open(bridge.log).read())
        r = request(n, SetParameters, "set_parameters", SetParameters.Request(parameters=[Parameter(name=name, value=value(1.0))]))
        check(f"undeclared '{name}' rejected with a log line", not r.results[0].successful and "parameter change REJECTED" in log_tail(since), quiet=True)
    before = get(["gravity_comp_scale", "max_joint_velocity"])
    r = request(n, SetParametersAtomically, "set_parameters_atomically", SetParametersAtomically.Request(parameters=[
        Parameter(name="gravity_comp_scale", value=value(0.7)), Parameter(name="max_joint_velocity", value=value(0.5))]))
    check("atomic batch with one forbidden name: nothing changes", not r.result.successful and get(list(before)) == before)

    print("== local: during a trajectory")
    check("engage", request(n, Trigger, "engage", Trigger.Request()).success and wait(lambda: diag.get("state") == "ACTIVE", 8))
    left = ActionClient(n, FJT, "/left_arm_controller/follow_joint_trajectory"); left.wait_for_server(10)
    g = FJT.Goal(); g.trajectory.joint_names = LJ
    for t, v in ((0, q[15:22]), (6, [x + (0.8 if k == 3 else 0) for k, x in enumerate(q[15:22])])):
        p = JointTrajectoryPoint(positions=[float(x) for x in v]); p.time_from_start.sec = t; g.trajectory.points.append(p)
    f = left.send_goal_async(g); rclpy.spin_until_future_complete(n, f, timeout_sec=10)
    spin(0.5)
    for name, v in (("gravity_comp_scale", 0.5), ("default_goal_tolerance", 0.1), ("tracking_error_limit", 0.2)):
        set_one(n, name, v, False, "moving")
    r = f.result().get_result_async(); rclpy.spin_until_future_complete(n, r, timeout_sec=20)
    check("the trajectory finished normally", r.result().result.error_code == 0)

    print("== through zenoh (laptop domain 7)")
    start(["bash", f"{WS}/scripts/run_zenoh_laptop.sh", "--test-orin"], "zenoh_orin.log"); spin(3)
    start(["bash", f"{WS}/scripts/run_zenoh_laptop.sh", "--test-laptop"], "zenoh_laptop.log")
    check("set_parameters visible through zenoh", wait(lambda: any(s[0] == "/g1_arm_bridge/set_parameters" for s in lap.get_service_names_and_types()), 30))
    spin(2)
    for name, v in GOOD:
        set_one(lap, name, v, True, "zenoh")
    for name, v in BAD:
        set_one(lap, name, v, False, "zenoh")
    for name, v in (("max_joint_velocity", 0.5), ("tracking_error_time", 1.0), ("arm_damping_kd", 0.1), ("require_heartbeat", False),
                    ("lowstate_timeout", 10.0), ("return_shoulder_roll", 0.5), ("body_kp", [200.0] * 29), ("dry_run", True), ("use_sim_time", True),
                    ("single_publisher_guard", False), ("hands_enabled", True), ("start_tolerance", 3.0)):
        set_one(lap, name, v, False, "zenoh")
    visible = sorted(s[0] for s in lap.get_service_names_and_types() if s[0].startswith("/g1_arm_bridge/"))
    check("only engage, release and set_parameters are routed to the laptop", visible == ["/g1_arm_bridge/engage", "/g1_arm_bridge/release", "/g1_arm_bridge/set_parameters"], str(visible))
    check("bridge still ACTIVE after all of it", diag.get("state") == "ACTIVE", f"({diag.get('state')})")
    request(n, Trigger, "release", Trigger.Request()); wait(lambda: diag.get("state") == "IDLE", 30)
    print("      sample rejection log lines:")
    for line in [x for x in open(bridge.log).read().splitlines() if "REJECTED" in x][:3]:
        print("        " + line.split("]: ", 1)[-1][:170])
finally:
    for p in reversed(procs):
        stop(p)
    alive[0] = False
    th.join(2); rclpy.shutdown(); rclpy.shutdown(context=lap_ctx)
print(f"RESULT: {count[0]} checks,", "ALL PASS" if not fails else f"FAILED {len(fails)}: {fails[:20]}")
sys.exit(1 if fails else 0)
