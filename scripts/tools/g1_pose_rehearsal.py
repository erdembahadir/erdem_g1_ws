#!/usr/bin/env python3
"""Rehearsal of the per-arm workflow in the simulator, wired like the real robot. Needs a freshly started simulator (scripts/run_sim.sh), inside a
g1 SIM shell:   python3 scripts/tools/g1_pose_rehearsal.py [--gravity-comp]
Domain 0 plays the Orin (lowcmd bridge, zenoh router), domain 7 the laptop (zenoh client, real.launch.py, g1_pose_goal.py, single-joint moves).
This script only observes /lowstate and /lowcmd on domain 0. --gravity-comp: motion cases only, with the bridge's gravity compensation on."""
import math, os, re, signal, subprocess, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from unitree_hg.msg import LowCmd, LowState

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import g1_pose_goal as P

WS = os.environ["G1_WS"]
assert os.environ.get("G1_MODE") == "sim", "simulator shell only: this test commands the motors"
OUT = os.environ.get("G1_TEST_OUT", "/tmp")
GC = "--gravity-comp" in sys.argv
NAMES = [f"{s}_{j}_joint" for s in ("left", "right") for j in ("hip_pitch", "hip_roll", "hip_yaw", "knee", "ankle_pitch", "ankle_roll")] + \
        ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint"] + P.arm_joints("left") + P.arm_joints("right")
HANDS = ["-p", "hand_state_topic_left:=/lf/dex3/left/state", "-p", "hand_state_topic_right:=/lf/dex3/right/state"]
procs, fails = [], []


def start(cmd, log, domain=0, stdin=None):
    p = subprocess.Popen(cmd, stdout=open(f"{OUT}/{log}", "w"), stderr=subprocess.STDOUT, start_new_session=True,
                         stdin=subprocess.PIPE if stdin is not None else subprocess.DEVNULL, env=dict(os.environ, PYTHONUNBUFFERED="1", ROS_DOMAIN_ID=str(domain)))
    if stdin is not None:
        p.stdin.write(stdin.encode()); p.stdin.close()
    p.log = f"{OUT}/{log}"
    procs.append(p)
    return p


def stop(p, sig=signal.SIGINT, wait=15):
    if p.poll() is None:
        os.killpg(p.pid, sig)
        try:
            p.wait(wait)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)
    try:
        time.sleep(0.5); os.killpg(p.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


rclpy.init()
n = rclpy.create_node("g1_pose_rehearsal")
meas, cmd, diag, js = {}, {}, {}, {}   # js: /joint_states, which has the finger angles the clearance needs
track = None   # [first measured, max measured change, first command, max command change]


def on_state(m):
    meas.update({name: m.motor_state[i].q for i, name in enumerate(NAMES)})
    if track:
        for k, v in meas.items():
            track[1][k] = max(track[1].get(k, 0), abs(v - track[0].setdefault(k, v)))


def on_cmd(m):
    cmd.update({name: m.motor_cmd[i].q for i, name in enumerate(NAMES)})
    if track:
        for k, v in cmd.items():
            track[3][k] = max(track[3].get(k, 0), abs(v - track[2].setdefault(k, v)))


n.create_subscription(LowState, "/lowstate", on_state, 1)
n.create_subscription(LowCmd, "/lowcmd", on_cmd, qos_profile_sensor_data)
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 10)
n.create_subscription(JointState, "/joint_states", lambda m: js.update(zip(m.name, m.position)), 10)
geo = P.Geometry()


def spin(s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(n, timeout_sec=0.01)


def wait_for(cond, timeout=60):
    end = time.time() + timeout
    while time.time() < end:
        spin(0.05)
        if cond():
            return True
    return False


def laptop_service(name):
    p = start(["timeout", "30", "ros2", "service", "call", f"/g1_arm_bridge/{name}", "std_srvs/srv/Trigger"], f"{name}.log", domain=7)
    wait_for(lambda: p.poll() is not None, 40)
    return "success=True" in open(p.log).read()


def palm(side):
    return geo.pose(js, f"{side}_hand_palm_link")


def measured(side, label):
    """worst change of the non-moving arm and of waist/legs since track was started (measured, and commanded)"""
    other = "right" if side == "left" else "left"
    om, oc = (max(track[i].get(k, 0) for k in P.arm_joints(other)) for i in (1, 3))
    body = max(track[1].get(k, 0) for k in NAMES[:15])
    check(f"{label}: {other} arm stays (<= 0.01 rad)", om <= 0.01 and oc <= 1e-6, f"(measured {om:.4f}, command {oc:.6f} rad; waist/legs measured {body:.4f})")


def run_tool(label, args, answers="y\ny\n", expect=0, during=None, side=None, show=True):
    global track
    spin(1.5)
    side = side or args[args.index("--arm") + 1]
    p0, c0 = palm(side), geo.clearance(js, side)[0]
    track = [{}, {}, {}, {}]
    spin(0.3)
    p = start(["python3", f"{WS}/scripts/tools/g1_pose_goal.py", *args], f"tool_{label.replace(' ', '_')}.log", domain=7, stdin=answers)
    if during:
        during(p)
    wait_for(lambda: p.poll() is not None, 150)
    spin(1.0)
    text = open(p.log).read()
    print(f"== {label}: g1_pose_goal.py {' '.join(args)}")
    if show:
        for line in text.splitlines():
            if re.search(r"move:|max joint disp|clearance to body|predicted|REJECTED|REACHED|error to goal|RETURNED|WARNING|measured max|Ctrl-C|touches|NOT moving", line):
                print("      " + line.strip()[:210])
    check(f"{label}: exit {expect}", p.poll() == expect, f"(got {p.poll()})")
    measured(side, label)
    step = palm(side).translation - p0.translation
    print(f"      ground truth: {side} palm moved ({step[0] * 100:+.1f}, {step[1] * 100:+.1f}, {step[2] * 100:+.1f}) cm, clearance {c0 * 100:.1f} -> {geo.clearance(js, side)[0] * 100:.1f} cm")
    track = None
    return text


def clear_hips():
    print("== clear the hips: shoulder roll outward in 10 deg steps until the clearance is >= 6 cm")
    for side, deg in (("left", 10), ("right", -10)):
        for step in range(1, 5):
            c = geo.clearance(js, side)[0]
            if c >= 0.06:
                break
            p = start(["python3", f"{WS}/scripts/tools/g1_single_joint_move.py", "--yes", "--stay", "--joint", f"{side}_shoulder_roll_joint", "--deg", str(deg)],
                      f"clear_{side}{step}.log", domain=7)
            wait_for(lambda: p.poll() is not None, 60)
            spin(1.5)
            print(f"      {side} step {step}: exit {p.poll()}, clearance {c * 100:.1f} -> {geo.clearance(js, side)[0] * 100:.1f} cm, "
                  f"measured roll {math.degrees(meas[side + '_shoulder_roll_joint']):+.1f} deg")
        check(f"{side} hand clear of the body", geo.clearance(js, side)[0] >= 0.05)


def moving():
    return cmd and any(abs(cmd[k] - moving.ref[k]) > 0.05 for k in P.arm_joints("left"))


try:
    assert n.count_publishers("/lowcmd") == 0, "something else is publishing /lowcmd"
    extra = ["-p", "gravity_comp:=true"] if GC else []
    b = start(["bash", f"{WS}/docker/run_bridge_lowcmd.sh", "live", *HANDS, *extra], "bridge.log", stdin="live\n")
    start(["bash", f"{WS}/scripts/run_zenoh_laptop.sh", "--test-orin"], "zenoh_orin.log"); spin(3)
    start(["bash", f"{WS}/scripts/run_zenoh_laptop.sh", "--test-laptop"], "zenoh_laptop.log"); spin(3)
    launch = start(["ros2", "launch", "g1_moveit_config", "real.launch.py", "zenoh:=false", "use_rviz:=False"], "real_launch.log", domain=7)
    check("bridge IDLE, heartbeat through zenoh", wait_for(lambda: diag.get("state") == "IDLE" and 0 <= float(diag.get("heartbeat_age_s", -1)) < 0.5, 60))
    spin(5)
    check("engage from the laptop side", laptop_service("engage") and wait_for(lambda: diag.get("state") == "ACTIVE", 10))
    spin(2)
    for side in ("left", "right"):
        print(f"      resting: {side} clearance {geo.clearance(js, side)[0] * 100:.1f} cm")
    for side in ("left", "right"):
        if geo.clearance(js, side)[0] <= 0.0:
            run_tool(f"{side} start in contact", ["--arm", side, "--dxyz", "0", "0", "5"], expect=1)
    clear_hips()
    print("== working posture, in limited steps (g1_pose_goal.py --ready)")
    for side in ("left", "right"):
        for step in range(1, 12):
            text = run_tool(f"{side} ready step {step}", ["--arm", side, "--ready"], answers="y\n", show=False)
            line = [x for x in text.splitlines() if "STEP DONE" in x or "nothing to do" in x or "REJECTED" in x]
            print("      " + (line[0] if line else "?"))
            if "nothing to do" in text or "REJECTED" in text:
                break
        check(f"{side} at the working posture", "nothing to do" in text)
    print("== plan-only sweep from the working posture: 5 cm in each direction, orientation kept")
    for side in ("left", "right"):
        for name, d in (("+x", (5, 0, 0)), ("-x", (-5, 0, 0)), ("+y", (0, 5, 0)), ("-y", (0, -5, 0)), ("+z", (0, 0, 5)), ("-z", (0, 0, -5))):
            p = start(["python3", f"{WS}/scripts/tools/g1_pose_goal.py", "--arm", side, "--dxyz", *map(str, d), "--plan-only"], f"sweep_{side}{name}.log", domain=7)
            wait_for(lambda: p.poll() is not None, 90)
            t = open(p.log).read()
            why = re.search(r"REJECTED: (.*)", t)
            worst = re.search(r"max joint displacement along the plan: ([0-9.]+) rad", t)
            print(f"      {side} {name}: {'accepted' if p.poll() == 0 else 'rejected'}, max joint {worst.group(1) if worst else '-'} rad{'' if not why else '  ' + why.group(1)[:90]}")

    run_tool("left 5 cm up", ["--arm", "left", "--dxyz", "0", "0", "5"])
    text = run_tool("right 5 cm forward and back", ["--arm", "right", "--dxyz", "5", "0", "0", "--repeat-back"])
    spin(1.0)
    goal = palm("left").translation + (0.03, 0.02, 0.02)
    run_tool("left absolute", ["--arm", "left", "--xyz", *(f"{v:.3f}" for v in goal)])

    if not GC:
        run_tool("too far", ["--arm", "left", "--dxyz", "0", "0", "15"], expect=1)
        run_tool("rotation too large", ["--arm", "right", "--drpy", "0", "0", "30"], expect=1)
        run_tool("absolute too far", ["--arm", "right", "--xyz", "0.35", "-0.2", "0.2"], expect=1)
        run_tool("toward the body", ["--arm", "left", "--dxyz", "0", "-9", "0"], expect=1)
        run_tool("not confirmed", ["--arm", "left", "--dxyz", "0", "0", "3"], answers="n\n", expect=1)
        run_tool("unsafe-limits plan only", ["--arm", "left", "--dxyz", "0", "0", "13", "--unsafe-limits", "--plan-only"], expect=0)

        events = {}

        def cut(p):
            moving.ref = dict(cmd)
            check("heartbeat loss: motion started", wait_for(moving, 60))
            pids = []
            for d in os.listdir("/proc"):
                try:
                    if d.isdigit() and os.getpgid(int(d)) == launch.pid and b"g1_heartbeat.py" in open(f"/proc/{d}/cmdline", "rb").read():
                        pids.append(int(d))
                except OSError:
                    pass
            assert len(pids) == 1, pids
            events["pid"] = pids[0]
            t0 = time.time(); os.kill(pids[0], signal.SIGSTOP)
            check("heartbeat loss: LINK_LOST", wait_for(lambda: diag.get("state") == "LINK_LOST", 5), f"({time.time() - t0:.2f} s after the cut)")
            spin(1.0); events["hold"] = dict(cmd); spin(2.0)
            check("heartbeat loss: command frozen", max(abs(cmd[k] - events["hold"][k]) for k in NAMES) < 1e-6)
        run_tool("heartbeat lost mid-motion", ["--arm", "left", "--dxyz", "0", "4", "3"], expect=1, during=cut)
        os.kill(events["pid"], signal.SIGCONT); spin(2)
        check("heartbeat back: re-engage", diag["state"] == "LINK_LOST" and laptop_service("engage") and wait_for(lambda: diag.get("state") == "ACTIVE", 10))

        def interrupt(p):
            moving.ref = dict(cmd)
            check("Ctrl-C: motion started", wait_for(moving, 60))
            os.killpg(p.pid, signal.SIGINT)
            wait_for(lambda: p.poll() is not None, 20)
            spin(0.5); hold = dict(cmd); spin(2.0)
            check("Ctrl-C: command frozen, still ACTIVE", max(abs(cmd[k] - hold[k]) for k in NAMES) < 1e-6 and diag["state"] == "ACTIVE")
        run_tool("Ctrl-C mid-motion", ["--arm", "left", "--dxyz", "0", "-4", "3"], expect=1, during=interrupt)

    check("release from the laptop side", laptop_service("release") and wait_for(lambda: diag.get("state") == "IDLE", 40))
finally:
    for p in reversed(procs):
        stop(p)
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
