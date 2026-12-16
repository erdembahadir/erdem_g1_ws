#!/usr/bin/env python3
"""Output and exit status of the laptop control-shell helpers (scripts/laptop_aliases.sh) against the real bridge in DRY RUN with a fake /lowstate,
on its own DDS domain (lo, 43). /lowcmd is never published; ssh is not used. About 1.5 minutes.
Inside a g1 SIM shell:   python3 scripts/tools/g1_aliases_test.py"""
import os, signal, subprocess, sys, threading, time
os.environ["ROS_DOMAIN_ID"] = "43"
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from control_msgs.action import FollowJointTrajectory as FJT
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import Empty
from trajectory_msgs.msg import JointTrajectoryPoint
from std_srvs.srv import Trigger
from unitree_hg.msg import LowState, MotorState

WS = os.environ["G1_WS"]
assert os.environ.get("G1_MODE") == "sim", "simulator shell only"
OUT = os.environ.get("G1_TEST_OUT", "/tmp")
fails, fake = [], {"lowstate": False, "l2b": False}
diag, bridge = {}, None


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


def alias(command, answer=""):
    """run one helper; returns (exit status, non-blank output lines, seconds)"""
    t0 = time.time()
    r = subprocess.run(["bash", "-c", f'source "{WS}/scripts/laptop_aliases.sh"; {command}'], input=answer, text=True,
                       stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
    lines = [x for x in r.stdout.splitlines() if x.strip()]
    print(f"      $ {command}   -> exit {r.returncode}   {lines}", flush=True)
    return r.returncode, lines, time.time() - t0


def expect(name, command, code, pattern, answer="", lines=1):
    rc, out, dt = alias(command, answer)
    check(name, rc == code and len(out) == lines and pattern in (out[-1] if out else ""), f"(want exit {code}, '{pattern}', {dt:.1f} s)")


rclpy.init()
n = rclpy.create_node("g1_aliases_test")
sp = n.create_publisher(LowState, "/lowstate", 10)
hb = n.create_publisher(Empty, "/g1_arm_bridge/heartbeat", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))


def tick():
    if fake["lowstate"]:
        m = LowState()
        m.mode_machine = 5
        m.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
        m.motor_state = [MotorState() for _ in range(35)]
        r = [0] * 40
        if fake["l2b"]:
            r[2], r[3] = 0x20, 0x02
        m.wireless_remote = r
        sp.publish(m)


n.create_timer(0.005, tick)
n.create_timer(0.1, lambda: hb.publish(Empty()))
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 10)
fjt = ActionClient(n, FJT, "/left_arm_controller/follow_joint_trajectory")
ex = SingleThreadedExecutor(); ex.add_node(n)
alive = [True]


def spin():
    while alive[0]:
        ex.spin_once(timeout_sec=0.01)


thread = threading.Thread(target=spin, daemon=True); thread.start()


def wait(cond, timeout=30):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


try:
    print("== bridge not running")
    expect("engage, no service", "g1_engage", 3, "NO SERVICE")
    expect("gscale, no service", "g1_gscale 0.5", 3, "NO SERVICE")
    rc, out, _ = alias("g1_diag")
    check("diag, no bridge", rc != 0 and len(out) == 1 and "NO DATA" in out[0])

    print("== service visible, no reply (a stand-in server that never answers in time)")
    mute_node, unblock = rclpy.create_node("g1_aliases_mute"), threading.Event()

    def mute(_req, res):
        unblock.wait(40)
        return res

    mute_node.create_service(Trigger, "/g1_arm_bridge/engage", mute)
    mex = SingleThreadedExecutor(); mex.add_node(mute_node)
    running = [True]
    mt = threading.Thread(target=lambda: [mex.spin_once(timeout_sec=0.05) for _ in iter(lambda: running[0], False)], daemon=True); mt.start()
    expect("engage, no reply", "g1_engage", 124, "TIMEOUT")
    running[0] = False; unblock.set(); mt.join(5)
    mex.shutdown(); mute_node.destroy_node()
    time.sleep(2)

    print("== bridge up (dry), no /lowstate yet")
    bridge = subprocess.Popen([f"{WS}/docker/run_bridge_lowcmd.sh", "dry"], env=dict(os.environ, G1_WS_DIR=WS, G1_SKIP_ENV="1"),
                              stdout=open(f"{OUT}/aliases_bridge.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
    check("diagnostics arrive", wait(lambda: diag.get("state") == "WAIT_STATE"))
    expect("engage refused before the publisher is created", "g1_engage", 1, "success=False  not ready: state WAIT_STATE, publisher not created yet")

    print("== publisher created")
    fake["lowstate"] = True
    check("IDLE", wait(lambda: diag.get("state") == "IDLE"))
    check("publisher created", wait(lambda: "command publisher on /lowcmd_dryrun created" in open(f"{OUT}/aliases_bridge.log").read()))
    time.sleep(1)
    expect("engage OK", "g1_engage", 0, "success=True  ramping in over 3 s")
    check("ACTIVE", wait(lambda: diag.get("state") == "ACTIVE", 15))
    rc, out, _ = alias("g1_diag")
    check("diag OK", rc == 0 and any("state: ACTIVE" in x for x in out))
    rc, out, _ = alias("g1_gscale 0.0")
    check("gscale accepted", rc == 0 and out == ["gscale 0.0: successful=True"])

    print("== gscale refused during a trajectory")
    goal = FJT.Goal()
    goal.trajectory.joint_names = ["left_elbow_joint"]
    for t, q in ((0, 0.0), (25, 0.3)):
        p = JointTrajectoryPoint(positions=[q]); p.time_from_start.sec = t
        goal.trajectory.points.append(p)
    fjt.wait_for_server(10)
    f = fjt.send_goal_async(goal)
    check("trajectory running", wait(f.done, 10) and f.result().accepted)
    rc, out, _ = alias("g1_gscale 0.5")
    check("gscale refused", rc == 1 and len(out) == 1 and out[0].startswith("gscale 0.5: successful=False  a trajectory is running: change ") and out[0].endswith(" while holding still"))   # the wording differs between bridge versions
    c = f.result().cancel_goal_async()
    check("trajectory canceled", wait(c.done, 10) and wait(lambda: diag.get("active_controllers") == "", 10))

    print("== release")
    expect("release answered n", "g1_release", 1, "nothing sent", answer="n\n", lines=2)
    expect("release OK", "g1_release", 0, "success=True  state ", answer="y\n", lines=2)
    check("back to IDLE", wait(lambda: diag.get("state") == "IDLE", 60))

    print("== after STOPPED")
    fake["l2b"] = True
    check("STOPPED", wait(lambda: diag.get("state") == "STOPPED", 10))
    fake["l2b"] = False
    expect("engage refused after STOPPED", "g1_engage", 1, "success=False  STOPPED by the remote e-stop: restart the bridge")
    expect("release refused after STOPPED", "g1_release", 1, "success=False  state STOPPED: remote e-stop", answer="y\n", lines=2)

    print("== g1_mode: exit status of the remote command passes through (ssh replaced by a shell function)")
    for code in (0, 7):
        rc, _, _ = alias(f"ssh() {{ return {code}; }}; g1_mode check")
        check(f"g1_mode returns {code}", rc == code)
finally:
    if bridge is not None and bridge.poll() is None:
        os.killpg(bridge.pid, signal.SIGINT)
        try:
            bridge.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(bridge.pid, signal.SIGKILL)
    alive[0] = False
    thread.join(2)
    rclpy.shutdown()
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
