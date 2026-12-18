#!/usr/bin/env python3
"""The whole next robot session in the MuJoCo simulator, typed command by command into pseudo-terminals:
  "Orin" terminals   docker/g1_tool.sh, g1_up.sh, g1_status.sh, g1_down.sh  (unchanged; fake_orin/ stands in for docker and sudo)
  "laptop" terminal  scripts/g1_laptop_up.sh --loopback (real.launch.py, authenticated zenoh, the laptop aliases)
  the robot          unitree_mujoco (gravity, contacts, Dex3); L2+B is injected into /lowstate; a fake motion_switcher answers /api
Domain 0 is the Orin, domain 7 the laptop. Records measured arms, commands and hand-to-body clearance for every step.
Inside a g1 SIM shell, with a freshly started simulator (scripts/run_sim.sh) and nothing else:   python3 scripts/tools/g1_session_rehearsal.py
About 15 minutes. RViz itself is not clicked: per-arm goals go through g1_pose (plan, look, execute, the same move_group calls as RViz)."""
import glob, gzip, math, os, pty, re, select, signal, subprocess, sys, threading, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import g1_return_geometry as G
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from unitree_hg.msg import LowCmd, LowState

WS = os.environ["G1_WS"]
assert os.environ.get("G1_MODE") == "sim", "simulator shell only: this test commands the motors"
OUT = os.environ.get("G1_TEST_OUT", "/tmp")
FAKE = f"{WS}/scripts/tools/fake_orin"
ANSI = re.compile(r"\x1b\[[0-9;?]*[a-zA-Z]|\r")
fails, known, terms, procs = [], [], [], []
T_START = time.time()


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


class Term:
    """one terminal window: a shell on a pty"""

    def __init__(self, name, argv, env):
        self.name, self.buf, self.n = name, "", 0
        pid, fd = pty.fork()
        if pid == 0:
            os.chdir(WS)
            os.execvpe(argv[0], argv, env)
        self.pid, self.fd, self.alive = pid, fd, True
        self.log = open(f"{OUT}/term_{name}.log", "w")
        threading.Thread(target=self._read, daemon=True).start()
        terms.append(self)

    def _read(self):
        while self.alive:
            try:
                if not select.select([self.fd], [], [], 0.1)[0]:
                    continue
                data = os.read(self.fd, 4096)
            except OSError:
                break
            if not data:
                break
            text = ANSI.sub("", data.decode(errors="replace"))
            self.buf += text
            self.log.write(text); self.log.flush()
        self.alive = False

    def send(self, line):
        os.write(self.fd, (line + "\n").encode())

    def expect(self, pattern, timeout=60, since=0):
        end = time.time() + timeout
        while time.time() < end:
            m = re.search(pattern, self.buf[since:])
            if m:
                return m
            time.sleep(0.05)
        return None

    def run(self, command, timeout=60, answers=()):
        """type a command, answer its prompts, wait for it to finish; returns (exit code, output)"""
        self.n += 1
        since = len(self.buf)
        mark = f"__DONE{self.n}_"
        self.send(f"{command}; echo {mark}$?__")
        for prompt, reply in answers:
            if self.expect(prompt, timeout, since):
                time.sleep(0.3); self.send(reply)
        m = self.expect(mark + r"(\d+)__", timeout, since)
        return (int(m.group(1)) if m else None), self.buf[since:]

    def close(self):
        if self.alive:
            try:
                os.killpg(self.pid, signal.SIGHUP)
            except ProcessLookupError:
                pass
        self.alive = False


# ---------------------------------------------------------------- the observer (Orin domain 0)
rclpy.init()
obs = rclpy.create_node("g1_session_observer")
latest = {"q": None, "cmd": None, "kp": 0.0, "hands": {}, "state": None, "diag": {}, "msg": None}
samples = []   # (label, q arms, commanded arms, hands, state, kp)
label = ["start"]


def on_state(m):
    latest["q"] = np.array([m.motor_state[i].q for i in range(15, 29)])
    latest["msg"] = m


tau_trace = None   # while a list: (time, feed-forward tau of the arm motors) of every /lowcmd message received


def on_cmd(m):
    latest["cmd"] = np.array([m.motor_cmd[i].q for i in range(15, 29)])
    latest["kp"] = m.motor_cmd[18].kp
    if tau_trace is not None:
        tau_trace.append((time.time(), np.array([m.motor_cmd[i].tau for i in range(15, 29)])))


def on_diag(m):
    latest["diag"] = {v.key: v.value for v in m.status[0].values}


def on_js(m):
    latest["hands"].update({n[:-6]: v for n, v in zip(m.name, m.position) if "_hand_" in n})


def record():
    if latest["q"] is not None and latest["hands"]:
        samples.append((label[0], latest["q"].copy(), None if latest["cmd"] is None else latest["cmd"].copy(), dict(latest["hands"]), latest["diag"].get("state"), latest["kp"]))


press = {"until": 0.0}
remote_pub = obs.create_publisher(LowState, "/lowstate", 10)


def inject():
    """the simulator has no remote: bursts of copies of its last /lowstate with L2+B set (the bridge needs 2 consecutive samples)"""
    if time.time() < press["until"] and latest["msg"] is not None:
        m = latest["msg"]
        r = [0] * 40; r[0], r[1], r[2], r[3] = 0x55, 0x51, 0x20, 0x02
        m.wireless_remote = r
        for _ in range(8):
            remote_pub.publish(m)


obs.create_subscription(LowState, "/lowstate", on_state, qos_profile_sensor_data)
obs.create_subscription(LowCmd, "/lowcmd", on_cmd, qos_profile_sensor_data)
obs.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", on_diag, 10)
obs.create_subscription(JointState, "/joint_states", on_js, 10)
obs.create_timer(0.05, record)
obs.create_timer(0.005, inject)
ex = SingleThreadedExecutor(); ex.add_node(obs)
alive = [True]
thread = threading.Thread(target=lambda: [ex.spin_once(timeout_sec=0.01) for _ in iter(lambda: alive[0], False)], daemon=True)
thread.start()


def wait(cond, timeout=30):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def state():
    return latest["diag"].get("state")


def rolls():
    return math.degrees(latest["q"][1]), math.degrees(latest["q"][8])


def step(name):
    label[0] = name
    print(f"== {name}", flush=True)


orin_env = dict(os.environ, PATH=f"{FAKE}:{os.environ['PATH']}", G1_FAKE_DOCKER=f"{OUT}/fake_docker", G1_SKIP_ENV="1", G1_C_WS=WS, PYTHONUNBUFFERED="1",
                G1_ZENOH_CMD=f"{WS}/scripts/run_zenoh_laptop.sh --test-orin", PS1="orin$ ",
                G1_BRIDGE_ARGS="-p hand_state_topic_left:=/lf/dex3/left/state -p hand_state_topic_right:=/lf/dex3/right/state")
os.makedirs(f"{OUT}/fake_docker", exist_ok=True)
bash = ["bash", "--noprofile", "--norc", "-i"]

try:
    sw = subprocess.Popen(["python3", f"{WS}/scripts/tools/fake_motion_switcher.py"], stdout=open(f"{OUT}/fake_switcher.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
    procs.append(sw)
    check("simulator publishes /lowstate", wait(lambda: latest["q"] is not None, 20))
    A, B = Term("orinA", bash, orin_env), Term("orinB", bash, orin_env)

    step("Orin checks: mode, release, remote")
    rc, out = A.run("sudo ./docker/g1_tool.sh mode check", 60, answers=[(r"Continue\? \[y/N\]", "y")])
    check("mode check: name='ai'", rc == 0 and "name='ai'" in out)
    rc, out = A.run("sudo ./docker/g1_tool.sh mode release --robot-supported", 60, answers=[(r"Continue\? \[y/N\]", "y")])
    check("mode release: released, /lowcmd 0 messages/s", rc == 0 and "name=''" in out and "0 messages/s" in out)
    since = len(A.buf)
    A.send("sudo ./docker/g1_tool.sh remote")
    check("remote monitor runs", A.expect(r"samples in 5 s|pressed:", 30, since) is not None)
    press["until"] = time.time() + 1.0
    check("remote monitor decodes L2 + B and says it would STOP", A.expect(r"pressed: L2 \+ B", 10, since) is not None and A.expect(r"would STOP", 10, since) is not None)
    os.write(A.fd, b"\x03"); time.sleep(2.0)

    step("g1_up live")
    since = len(A.buf)
    A.send("sudo ./docker/g1_up.sh live")
    check("g1_up asks to type 'live'", A.expect(r"Type 'live' to continue:", 90, since) is not None)
    A.send("live")
    check("startup check passed, publisher created", A.expect(r"command publisher on /lowcmd created", 60, since) is not None)
    check("bridge IDLE", wait(lambda: state() == "IDLE", 20))
    rc, out = B.run("sudo ./docker/g1_up.sh live", 60)
    check("a second g1_up is refused", rc != 0 and "already running" in out)
    rc, out = B.run("sudo ./docker/g1_status.sh", 90)
    check("g1_status: IDLE, remote_data, 3 processes", rc == 0 and "state: IDLE" in out and out.count(": running (pid") == 3 and "remote_data" in out)

    step("laptop up")
    L = Term("laptop", ["bash", f"{WS}/scripts/g1_laptop_up.sh", "--loopback"], dict(os.environ, PYTHONUNBUFFERED="1"))
    check("laptop control shell", L.expect(r"\[g1-sim\].*\$ ", 120) is not None)
    time.sleep(3)
    rc, out = L.run(f"export PATH={FAKE}:$PATH; g1_help", 30)
    check("aliases loaded", rc == 0 and "g1_engage" in out)

    def engage(tag):
        for attempt in range(6):   # the heartbeat needs a few seconds through zenoh after a bridge (re)start
            rc, out = L.run("g1_engage", 30)
            if "success=True" in out:
                break
            time.sleep(2)
        check(f"{tag}: engage, robot does not move", "success=True" in out and wait(lambda: state() == "ACTIVE", 10), f"(attempt {attempt + 1})")

    step("engage (first)")
    before = latest["q"].copy()
    engage("first")
    time.sleep(1.5)
    check("engage moved nothing (max 0.05 rad)", float(np.max(np.abs(latest["q"] - before))) < 0.05, f"({np.max(np.abs(latest['q'] - before)):.3f} rad)")

    step("L2+B stop")
    t0 = time.time(); press["until"] = t0 + 0.5
    check("STOPPED", wait(lambda: state() == "STOPPED", 3), f"({time.time() - t0:.2f} s)")
    time.sleep(1.5)
    check("damping: kp 0", latest["kp"] == 0.0)
    rc, out = L.run("g1_diag", 30)
    check("g1_diag shows STOPPED", "state: STOPPED" in out)
    rc, out = L.run("g1_engage", 30)
    check("engage refused after the stop", "success=False" in out and "restart the bridge" in out)

    step("restart: g1_down, g1_up")
    rc, out = B.run("sudo ./docker/g1_down.sh", 120)
    check("g1_down stops everything without asking when STOPPED", rc == 0 and "bridge: stopped" in out and "recorder: stopped" in out and "Release now" not in out and "zenoh: stopped" in out)
    check("g1_up's terminal is back", A.expect(r"the bridge has exited", 20, since) is not None)
    since = len(A.buf)
    A.send("sudo ./docker/g1_up.sh live")
    A.expect(r"Type 'live' to continue:", 90, since); A.send("live")
    check("bridge up again", A.expect(r"command publisher on /lowcmd created", 60, since) is not None and wait(lambda: state() == "IDLE", 20))
    time.sleep(8)
    step("engage (after restart)")
    engage("after restart")

    def shoulders(comp):
        """g1_joint steps out to 48 / -27 deg. With comp off the sag can stall the steps short of the target: a known limitation, printed as KNOWN."""
        for i, side, deg, target, floor in ((0, "left", 10, 48, 35), (1, "right", -10, -27, 20)):
            label[0] = f"shoulder out {side}, comp {'on' if comp else 'off'}"
            done = lambda: rolls()[i] * deg / 10 >= abs(target)
            steps, ok = 0, True
            while not done() and steps < 9 and ok:
                rc, out = L.run(f"g1_joint --joint {side}_shoulder_roll_joint --deg {deg} --stay", 90, answers=[(r"Continue\? \[y/N\]", "y")])
                time.sleep(0.5)
                steps, ok = steps + 1, rc == 0
                if not ok:
                    print(out[-400:])
            where = f"(measured roll {rolls()[i]:+.1f} deg, target {target:+d}, {steps} steps)"
            name = f"{side} shoulder out, comp {'on' if comp else 'off'}"
            if not comp and not done() and ok and steps == 9 and state() == "ACTIVE" and abs(rolls()[i]) >= floor:
                known.append(f"{name}: stalled at {rolls()[i]:+.1f} deg (g1_joint steps from the measured angle)")
                print(f"  [KNOWN] {name}: short of the target, expected without gravity comp {where}", flush=True)
            else:
                check(name, ok and done() and state() == "ACTIVE", where)

    step("shoulders out, comp off: as far as the sag allows")
    shoulders(comp=False)

    def gravity(tag):
        label[0] = f"gravity {tag}"
        time.sleep(3.0)
        rc, out = B.run("sudo ./docker/g1_tool.sh gravity", 90)
        line = next((x for x in out.splitlines() if "CONSISTENT" in x or "NOT JUDGED" in x), "no verdict")
        err = float(np.max(np.abs(latest["cmd"] - latest["q"])))
        check(f"gravity check at {tag}: CONSISTENT", rc == 0 and "CONSISTENT on all" in out, f"({line.strip()[:90]}; max |cmd - measured| {err:.3f} rad)")

    step("gravity compensation 0 -> 0.5 -> 1.0")
    for scale in ("0.0", "0.5", "1.0"):
        label[0] = f"gravity {scale}"
        rc, out = L.run(f"g1_gscale {scale}", 30)
        check(f"g1_gscale {scale} accepted", "successful=True" in out, "")
        wait(lambda: abs(float(latest["diag"].get("gravity_comp_scale", -1)) - float(scale)) < 1e-6, 10)
        gravity(scale)

    step("shoulders to 48 / -27, comp on")
    shoulders(comp=True)

    def pose(args, tag, answers=1):
        label[0] = tag
        return L.run(f"g1_pose {args}", 240, answers=[(r"Send this plan to the robot\? \[y/N\]", "y")] * answers)

    step("g1_pose --ready")
    for side in ("left", "right"):
        for k in range(1, 14):
            rc, out = pose(f"--arm {side} --ready", f"ready {side}")
            if "nothing to do" in out or rc != 0 or ("STEP DONE" in out and "run the same command again" not in out):
                break
        check(f"{side} at the working posture after {k} calls", rc == 0, "" if rc == 0 else out[-300:])

    step("per-arm palm goals (plan, look, execute)")
    errors = []
    for side, d in (("left", "0 0 5"), ("left", "-3 0 0"), ("left", "0 3 0"), ("right", "0 0 5"), ("right", "-3 0 0"), ("right", "0 -3 0"), ("left", "0 0 -4"), ("right", "3 0 0")):
        rc, out = pose(f"--arm {side} --dxyz {d}", f"goal {side} {d}")
        m = re.search(r"error to goal: ([0-9.]+) mm, ([0-9.]+) deg", out)
        planned = re.search(r"minimum along plan (-?[0-9.]+) cm", out)
        if m:
            errors.append((side, d, float(m.group(1)), float(m.group(2))))
            print(f"      {side} dxyz {d} cm: palm error {m.group(1)} mm, {m.group(2)} deg; planned clearance {planned.group(1)} cm", flush=True)
        else:
            why = re.search(r"REJECTED: (.*)", out)
            print(f"      {side} dxyz {d} cm: not executed: {why.group(1)[:120] if why else out[-200:]}", flush=True)
    check("palm goals executed, error <= 10 mm", len(errors) >= 6 and max(e[2] for e in errors) <= 10.0,
          f"({len(errors)}/8 executed, worst {max((e[2] for e in errors), default=-1):.1f} mm)")

    step("both_arms 'ready' (plan, execute, as from RViz)")
    label[0] = "both_arms ready"
    rc, out = L.run(f"python3 {WS}/scripts/tools/g1_group_goal.py both_arms ready", 180, answers=[(r"Execute\? \[y/N\]", "y")])
    print("      " + "\n      ".join(x for x in out.splitlines() if re.search(r"planned|executed|clearance", x)))
    check("both_arms ready executed", rc == 0)
    time.sleep(2.0)

    step("safe release")
    label[0] = "release"
    log0 = len(A.buf)
    rc, out = L.run("g1_release", 60, answers=[(r"Release now\? \[y/N\]", "y")])
    check("release accepted", "success=True" in out)
    check("released to IDLE without TRACKING_ABORT", wait(lambda: state() == "IDLE", 40) and "TRACKING_ABORT" not in A.buf[log0:])
    for line in A.buf[log0:].splitlines():
        if "return: " in line and "arm" in line:
            print("      " + line.split("]: ", 1)[-1][:160])
    label[0] = "after release"
    time.sleep(5.0)

    step("release refused by answering n, then g1_down while ACTIVE")
    engage("third")
    since_b = len(B.buf)
    rc, out = B.run("sudo ./docker/g1_down.sh", 60, answers=[(r"Release now\? \[y/N\]", "n")])
    check("g1_down answered n: nothing stopped", rc != 0 and "nothing stopped" in out and state() == "ACTIVE")
    label[0] = "g1_down release"
    rc, out = B.run("sudo ./docker/g1_down.sh", 150, answers=[(r"Release now\? \[y/N\]", "y")])
    check("g1_down releases and stops everything", rc == 0 and "bridge: stopped" in out and "zenoh: stopped" in out and "recorder: stopped" in out)
    # g1_down shows only the tail of the summary (short for the operator); the whole of it is in the recorder's log
    logs = sorted(f for f in glob.glob(f"{WS}/logs/*_recorder.log") if os.path.getmtime(f) > T_START)
    text = open(logs[-1]).read() if logs else ""
    check("recorder summary printed", "recorder summary:" in out and "csv:" in out and "===== summary" in text and "messages on /lowcmd" in text)
    for kind in ("lowstate", "lowcmd"):
        path = logs[-1].replace("_recorder.log", f"_{kind}.csv.gz") if logs else ""
        rows = sum(1 for _ in gzip.open(path)) - 1 if os.path.exists(path) else 0
        check(f"full log: /{kind} rows recorded", "full log: " in text and rows > 500, f"({rows} rows)")

    step("gravity check fails: comp back to 0, small move at the reachable posture, L2+B")
    since = len(A.buf)
    A.send("sudo ./docker/g1_up.sh live")
    A.expect(r"Type 'live' to continue:", 90, since); A.send("live")
    check("branch: bridge up", A.expect(r"command publisher on /lowcmd created", 60, since) is not None and wait(lambda: state() == "IDLE", 20))
    time.sleep(8)
    engage("branch")
    for i, side, deg, reach in ((0, "left", 10, 22), (1, "right", -10, 18)):   # about where the real arms got on 2026-12-14
        label[0] = f"branch shoulder {side}"
        for _ in range(6):
            if abs(rolls()[i]) >= reach:
                break
            L.run(f"g1_joint --joint {side}_shoulder_roll_joint --deg {deg} --stay", 90, answers=[(r"Continue\? \[y/N\]", "y")])
            time.sleep(0.5)
        check(f"branch: {side} shoulder at a reachable roll, comp off", abs(rolls()[i]) >= reach and state() == "ACTIVE", f"({rolls()[i]:+.1f} deg)")
    for scale in ("0.5", "1.0"):
        label[0] = f"branch gravity {scale}"
        rc, out = L.run(f"g1_gscale {scale}", 30)
        check(f"branch: g1_gscale {scale} accepted", rc == 0)
        wait(lambda: abs(float(latest["diag"].get("gravity_comp_scale", -1)) - float(scale)) < 1e-6, 10)
        time.sleep(3)
    print("      scripted: the gravity check at 1.0 is taken as failed -> F1")
    label[0] = "branch F1"
    tau_trace = []
    time.sleep(1.0)
    rc, out = L.run("g1_gscale 0.0", 30)
    check("branch F1: g1_gscale 0.0 accepted", rc == 0)
    check("branch F1: scale reaches 0", wait(lambda: abs(float(latest["diag"].get("gravity_comp_scale", -1))) < 1e-6, 10))
    time.sleep(1.5)
    trace, tau_trace = tau_trace, None
    size = np.array([np.abs(t).max() for _, t in trace])
    peak = float(size[:100].max())
    jump = max(float(np.abs(b[1] - a[1]).max()) for a, b in zip(trace, trace[1:]))
    ramp = [t for (t, _), v in zip(trace, size) if 0.05 * peak < v < 0.95 * peak]
    lasted = ramp[-1] - ramp[0] if ramp else 0.0
    check("branch F1: there was feed-forward torque to remove", peak > 0.5, f"(peak {peak:.2f} Nm)")
    check("branch F1: no torque step", jump < 0.1 * peak and 1.0 < lasted < 4.0, f"(largest change between messages {jump:.3f} Nm, 95 % -> 5 % in {lasted:.1f} s)")
    check("branch F1: feed-forward torque is 0 afterwards", size[-1] < 1e-6)
    time.sleep(3)
    check("branch F1: still ACTIVE", state() == "ACTIVE")
    label[0] = "branch F3"
    rc, out = L.run("g1_pose --arm left --dxyz 0 3 0", 240, answers=[(r"Send this plan to the robot\? \[y/N\]", "y")])
    print("      " + "\n      ".join(x.strip() for x in out.splitlines() if re.search(r"max joint disp|clearance to body|REJECTED|error to goal", x)))
    check("branch F3: small g1_pose move executed within the normal limits", rc == 0 and "error to goal" in out and "limit overridden" not in out)
    seg = [s for s in samples if s[0].startswith("branch")]
    far = (math.degrees(max(s[1][1] for s in seg)), math.degrees(min(s[1][8] for s in seg)))
    check("branch: the shoulders never went to 48 / -27", far[0] < 48 and far[1] > -48 and "--ready" not in L.buf[-len(out):], f"(furthest rolls {far[0]:+.1f} / {far[1]:+.1f} deg)")
    label[0] = "branch F4"
    press["until"] = time.time() + 0.5
    check("branch F4: L2+B ends it, STOPPED", wait(lambda: state() == "STOPPED", 3))
    time.sleep(1.5)
    check("branch F4: damping, kp 0", latest["kp"] == 0.0)
    rc, out = B.run("sudo ./docker/g1_down.sh", 120)
    check("branch F4: g1_down stops everything without a release", rc == 0 and "bridge: stopped" in out and "zenoh: stopped" in out and "Release now" not in out)

    step("end: mode restore, laptop exit")
    rc, out = A.run("sudo ./docker/g1_tool.sh mode restore", 60, answers=[(r"Continue\? \[y/N\]", "y")])
    check("mode restore (against the fake service): name='ai'", rc == 0 and "name='ai'" in out)
    since = len(L.buf)
    L.send("exit")
    check("laptop launch stopped", L.expect(r"launch stopped", 60, since) is not None)
    rc, out = B.run("sudo ./docker/g1_status.sh", 90)
    check("g1_status: nothing running", out.count(": not running") == 3)
finally:
    for t in terms:
        t.close()
    for p in procs:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
    alive[0] = False
    thread.join(2)
    rclpy.shutdown()

    # ------------------------------------------------------------ per step: tracking error, the other arm, clearance on the MEASURED path
    print("== measured, per step (20 Hz samples): |cmd - measured| with the arms powered, other-arm drift, hand/wrist-to-body clearance [cm]")
    model = G.Model()
    labels = list(dict.fromkeys(s[0] for s in samples))
    print(f"      {'step':34s} {'samples':>7s} {'track':>6s} {'drift other':>11s} {'clear L':>8s} {'clear R':>8s}")
    worst_powered = 10.0
    for lb in labels:
        seg = [s for s in samples if s[0] == lb]
        powered = [s for s in seg if s[4] in ("ACTIVE", "RETURNING") and s[2] is not None]
        track = max((float(np.max(np.abs(s[2] - s[1]))) for s in powered), default=float("nan"))
        drift = ""
        for side, other in (("left", slice(7, 14)), ("right", slice(0, 7))):
            if re.match(rf"(ready|goal|shoulder out) {side}\b", lb):
                drift = f"{max(float(np.max(np.abs(s[1][other] - seg[0][1][other]))) for s in seg):.4f}"
        clear = [min(model.clearance(s[1], side, 0.3, s[3])[0] for s in seg[::2] + seg[-1:]) * 100 for side in ("left", "right")]
        if re.match(r"(ready|goal|both_arms)", lb):
            worst_powered = min(worst_powered, min(clear))
        print(f"      {lb:34s} {len(seg):7d} {track:6.3f} {drift:>11s} {clear[0]:8.1f} {clear[1]:8.1f}")
    check("hands >= 4 cm from the body on every ready / goal / both_arms path", worst_powered >= 4.0, f"(min {worst_powered:.1f} cm)")
    for k in known:
        print(f"KNOWN LIMITATION: {k}")
    print("RESULT:", ("ALL PASS" + (f" ({len(known)} known limitation{'s' * (len(known) > 1)}, listed above)" if known else "")) if not fails else f"FAILED: {fails}", flush=True)
    sys.exit(1 if fails else 0)
