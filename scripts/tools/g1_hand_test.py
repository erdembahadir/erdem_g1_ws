#!/usr/bin/env python3
"""Dex3 hands on the REAL lowcmd profile with a FAKE robot (bridge started with -p hands_enabled:=true): kp ramp-in, g1_hand.py close/open on both
hands (left thumb_2 reads -0.056, past its limit 0), L2+B during a hand move damps the hand motors.
Inside a g1 SIM shell with NO simulator, laptop launch or zenoh running:   python3 scripts/tools/g1_hand_test.py"""
import os, signal, subprocess, sys, tempfile, threading, time
import rclpy, yaml
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from control_msgs.action import FollowJointTrajectory as FJT
from diagnostic_msgs.msg import DiagnosticArray
from std_srvs.srv import Trigger
from trajectory_msgs.msg import JointTrajectoryPoint
from unitree_hg.msg import LowCmd, LowState, HandState, HandCmd, MotorState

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
hq = {"left": [0.0, 0.0, -0.056, 0.0, 0.0, 0.0, 0.0], "right": [0.0] * 7}   # Dex3 motor order: thumb_0 1 2, middle_0 1, index_0 1
remote = {"held": []}
hcmds = {"left": [], "right": []}
rclpy.init()
robot = rclpy.create_node("g1_fake_robot")
n = rclpy.create_node("g1_hand_test")
sp = robot.create_publisher(LowState, "/lowstate", 10)
hp = {s: robot.create_publisher(HandState, f"/dex3/{s}/state", 10) for s in ("left", "right")}


def tick():
    s = LowState(); s.mode_machine = 5; s.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
    for i in range(29):
        s.motor_state[i].q = float(q[i])
    r = [0] * 40
    for byte, mask in remote["held"]:
        r[byte] |= mask
    s.wireless_remote = r
    sp.publish(s)
    for side, p in hp.items():
        h = HandState(); h.motor_state = [MotorState() for _ in range(7)]
        for k in range(7):
            h.motor_state[k].q = float(hq[side][k])
        p.publish(h)


def on_lowcmd(m):
    for i in range(29):
        if m.motor_cmd[i].kp > 0:
            q[i] = m.motor_cmd[i].q


def on_hand(side):
    def cb(m):
        c = m.motor_cmd
        hcmds[side].append((time.time(), [c[k].q for k in range(7)], [c[k].kp for k in range(7)], [c[k].kd for k in range(7)], [c[k].tau for k in range(7)]))
        for k in range(7):
            if c[k].kp > 0:
                hq[side][k] += 0.2 * (c[k].q - hq[side][k])   # a hand that follows its command
    return cb


robot.create_subscription(LowCmd, "/lowcmd", on_lowcmd, 100)
for s in ("left", "right"):
    robot.create_subscription(HandCmd, f"/dex3/{s}/cmd", on_hand(s), 100)
robot.create_timer(0.002, tick)
ex = SingleThreadedExecutor(); ex.add_node(robot)
alive = [True]
th = threading.Thread(target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: alive[0], False)], daemon=True)
th.start()
diag = {}
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 50)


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


def hand(what, side, timeout=40):
    p = subprocess.run(["timeout", str(timeout), "python3", f"{WS}/scripts/tools/g1_hand.py", what, side, "--yes"], capture_output=True, text=True,
                       env=dict(os.environ, PYTHONUNBUFFERED="1"))
    return p.stdout + p.stderr


try:
    start(["python3", f"{WS}/scripts/tools/g1_heartbeat.py"], "heartbeat.log")
    t_start = time.time()
    b = start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", "live", "-p", "hands_enabled:=true"], "hand_live.log", stdin="live\n")
    check("bridge up with hands enabled", wait(lambda: "heartbeat_age_s" in diag and len(hcmds["left"]) > 10, 30))
    check("log says hands ENABLED", "hands ENABLED" in open(b.log).read())
    left = hcmds["left"]
    spin(2.5)
    kp0 = max(left[0][2]); kpn = min(left[-1][2])
    check("kp ramps in from the first hand command (first kp < 0.2, then 1.5)", kp0 < 0.2 and abs(kpn - 1.5) < 1e-3 and abs(left[-1][3][0] - 0.1) < 1e-6, f"(first max {kp0:.3f}, last {kpn:.3f}, kd {left[-1][3][0]:.2f})")
    check("holds the hand where it is, thumb_2 at its raw -0.056", abs(left[-1][1][2] + 0.056) < 1e-3, f"(q {left[-1][1][2]:.3f})")
    check("engage", call("engage").success and wait(lambda: diag.get("state") == "ACTIVE", 8))
    out = hand("close", "left"); print("   ", out.strip().splitlines()[-1] if out.strip() else "(no output)")
    check("close left accepted and done (thumb_2 start -0.056 tolerated)", "DONE" in out, "" if "DONE" in out else out[:900])
    spin(1.0)
    check("left fingers closed (index_0 -0.785)", abs(hq["left"][5] + 0.785) < 0.03, f"(index_0 {hq['left'][5]:.3f})")
    out = hand("open", "left"); check("open left done", "DONE" in out, "" if "DONE" in out else out[:900])
    spin(1.0)
    check("left fingers open again", abs(hq["left"][5]) < 0.03 and abs(hq["left"][6]) < 0.03, f"(index_0 {hq['left'][5]:.3f})")
    out = hand("close", "right"); check("close right done", "DONE" in out, "" if "DONE" in out else out[:900])
    spin(1.0)
    check("right fingers closed (index_0 +0.785)", abs(hq["right"][5] - 0.785) < 0.03, f"(index_0 {hq['right'][5]:.3f})")
    print("== more hand commands")
    out = hand("left", "open")
    out = hand("grasp", "left"); check("grasp left done, index_0 at its limit -1.571", "DONE" in out and abs(hq["left"][5] + 1.5708) < 0.03, f"(index_0 {hq['left'][5]:.3f})" + ("" if "DONE" in out else out[:600]))
    out = hand("left", "point"); check("point left: index open, middle closed", "DONE" in out and abs(hq["left"][5]) < 0.03 and hq["left"][3] < -1.4, f"(index_0 {hq['left'][5]:.3f}, middle_0 {hq['left'][3]:.3f})" + ("" if "DONE" in out else out[:600]))
    out = hand("pinch", "right"); check("pinch right (mirrored): thumb_2 negative, index_0 positive", "DONE" in out and hq["right"][2] < -0.5 and hq["right"][5] > 0.3, f"(thumb_2 {hq['right'][2]:.3f}, index_0 {hq['right'][5]:.3f})" + ("" if "DONE" in out else out[:600]))
    p = subprocess.run(["timeout", "40", "python3", f"{WS}/scripts/tools/g1_hand.py", "left", "--joint", "index_0", "--deg", "-20", "--yes"], capture_output=True, text=True)
    check("--joint index_0 --deg -20 (absolute)", "DONE" in p.stdout and abs(hq["left"][5] + 0.349) < 0.03, f"(index_0 {hq['left'][5]:.3f})" + ("" if "DONE" in p.stdout else (p.stdout + p.stderr)[:600]))
    p = subprocess.run(["timeout", "40", "python3", f"{WS}/scripts/tools/g1_hand.py", "right", "--set", "index_0=0.4,thumb_2=-3.0", "--yes"], capture_output=True, text=True)
    check("--set clamps to the URDF limit (thumb_2 -3.0 -> -1.745) and says so", "clamped" in p.stdout and "DONE" in p.stdout and abs(hq["right"][2] + 1.745) < 0.03, f"(thumb_2 {hq['right'][2]:.3f})" + ("" if "DONE" in p.stdout else (p.stdout + p.stderr)[:600]))
    p = subprocess.run(["timeout", "20", "python3", f"{WS}/scripts/tools/g1_hand.py", "left", "--joint", "index_9", "--deg", "5", "--yes"], capture_output=True, text=True)
    check("unknown joint refused", "unknown joint" in p.stdout + p.stderr)
    out = hand("open", "left"); out += hand("open", "right")
    spin(1.0)
    # leave the right hand half-closed for the e-stop section
    out = hand("close", "right")
    print("== L2+B during a hand move")
    mover = subprocess.Popen(["python3", f"{WS}/scripts/tools/g1_hand.py", "open", "right", "--yes"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    spin(1.2)
    mid = hq["right"][5]
    t_press = time.time(); remote["held"] = [L2, B]
    check("STOPPED", wait(lambda: diag.get("state") == "STOPPED", 3))
    spin(2.0)
    mover.wait(20)
    after = [c for c in hcmds["right"] + hcmds["left"] if c[0] >= t_press]
    first = min((c for c in after if all(k == 0 for k in c[2])), key=lambda c: c[0], default=None)
    check("hand damping within 0.15 s of the press (kp 0)", first is not None and first[0] - t_press < 0.15, f"({(first[0] - t_press) * 1000 if first else -1:.0f} ms)")
    pre = [c for c in after if c[0] < first[0]]   # ordinary hold messages in the few ms between the press and the first damping message
    after = [c for c in after if c[0] >= first[0]]
    damp = [c for c in after if all(k == 0 for k in c[2])]
    check("every hand message after the stop is damping (kp 0, tau 0, kd 0.1)", len(damp) == len(after) and all(all(t == 0 for t in c[4]) and all(abs(v - 0.1) < 1e-6 for v in c[3]) for c in after), f"({len(after)} msgs after the first damping one, {len(pre)} ordinary ones before it)")
    check("the hand was mid-way when stopped", 0.05 < mid < 0.75, f"(index_0 {mid:.3f} of 0.785)")
    check("hand messages stop after about 1 s", after and 0.85 <= after[-1][0] - first[0] <= 1.3 and time.time() - after[-1][0] > 0.5, f"({after[-1][0] - first[0] if after else 0:.2f} s)")
    check("hand goal after STOPPED refused", "REJECTED" in hand("close", "left", 20))
    stop(b)
finally:
    for p in reversed(procs):
        stop(p)
    alive[0] = False
    th.join(2); rclpy.shutdown()
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
