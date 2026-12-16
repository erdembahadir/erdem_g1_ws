#!/usr/bin/env python3
"""The recorder and its full log against the real bridge in DRY RUN with a fake /lowstate, on its own DDS domain (lo, 44). /lowcmd is never published.
The fake values encode motor index and tick, so a wrong column or a torn row shows; the command columns are compared with an independent subscriber.
G1_OLD_RECORDER=<path to an older g1_armsdk_record.py> also runs that one on the same messages and compares summary and CSV. About 1 minute.
Inside a g1 SIM shell:   python3 scripts/tools/g1_recorder_test.py"""
import csv, gzip, math, os, signal, subprocess, sys, threading, time
os.environ["ROS_DOMAIN_ID"] = "44"
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from diagnostic_msgs.msg import DiagnosticArray
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
from unitree_hg.msg import LowCmd, LowState

WS = os.environ["G1_WS"]
assert os.environ.get("G1_MODE") == "sim", "simulator shell only"
OUT = os.path.join(os.environ.get("G1_TEST_OUT", "/tmp"), f"recorder_test_{os.getpid()}")
os.makedirs(OUT)
fails, diag, sent, ref, procs = [], {}, {}, {}, []


def check(name, ok, detail=""):
    print(f"  [{'PASS' if ok else 'FAIL'}] {name} {detail}", flush=True)
    if not ok:
        fails.append(name)


def f32(x):
    return float(f"{x:.7g}")


rclpy.init()
n = rclpy.create_node("g1_recorder_test")
sp = n.create_publisher(LowState, "/lowstate", 10)
hb = n.create_publisher(Empty, "/g1_arm_bridge/heartbeat", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
count = [0]


def tick():
    count[0] += 1
    k = count[0]
    m = LowState()
    m.mode_machine, m.tick = 5, k
    m.imu_state.quaternion = [1.0, 0.0, 0.0, 0.0]
    m.imu_state.gyroscope = [0.011, 0.022, 0.033]
    m.imu_state.accelerometer = [0.044, 0.055, 9.81]
    m.imu_state.rpy = [0.001, 0.002, (k % 100) * 1e-4]
    for i in range(29):
        s = m.motor_state[i]
        s.q, s.dq, s.tau_est = 0.05 + i * 1e-3, 0.001 * (i + 1), i + (k % 1000) * 1e-3
    sent[k] = True
    sp.publish(m)


def on_cmd(m, info):
    ref[f"{info['source_timestamp'] * 1e-9:.6f}"] = [[getattr(c, f) for c in list(m.motor_cmd)[:29]] for f in ("q", "dq", "kp", "kd", "tau")]


n.create_timer(0.002, tick)
n.create_timer(0.1, lambda: hb.publish(Empty()))
n.create_subscription(LowCmd, "/lowcmd_dryrun", on_cmd, QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT))
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 10)
engage, release = n.create_client(Trigger, "/g1_arm_bridge/engage"), n.create_client(Trigger, "/g1_arm_bridge/release")
ex = SingleThreadedExecutor(); ex.add_node(n)
alive = [True]


def spin():
    while alive[0]:
        ex.spin_once(timeout_sec=0.01)


def wait(cond, timeout=30):
    end = time.time() + timeout
    while time.time() < end:
        if cond():
            return True
        time.sleep(0.05)
    return False


def call(client):
    f = client.call_async(Trigger.Request())
    return wait(f.done, 15) and f.result().success


def start(name, argv, env=None):
    p = subprocess.Popen(argv, env=env, stdout=open(f"{OUT}/{name}.log", "w"), stderr=subprocess.STDOUT, start_new_session=True)
    procs.append(p)
    return p


def stop(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)
        try:
            p.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def read_gz(path):
    with gzip.open(path, "rt") as f:
        r = csv.reader(f)
        return next(r), list(r)


thread = None
try:
    recorder = os.path.join(WS, "scripts/tools/g1_armsdk_record.py")
    rec = start("recorder", [sys.executable, "-u", recorder, "--topic", "/lowcmd_dryrun", "--csv", f"{OUT}/t_record.csv"])
    old_path = os.environ.get("G1_OLD_RECORDER")
    old = start("recorder_old", [sys.executable, "-u", old_path, "--topic", "/lowcmd_dryrun", "--csv", f"{OUT}/old_record.csv"]) if old_path else None
    bridge = start("bridge", [f"{WS}/docker/run_bridge_lowcmd.sh", "dry", "-p", "hand_state_source:=command_echo"], dict(os.environ, G1_WS_DIR=WS, G1_SKIP_ENV="1"))
    thread = threading.Thread(target=spin, daemon=True); thread.start()
    check("bridge IDLE", wait(lambda: diag.get("state") == "IDLE"))
    check("publisher created", wait(lambda: "command publisher on /lowcmd_dryrun created" in open(f"{OUT}/bridge.log").read()))
    time.sleep(3)
    check("engage", call(engage))
    check("ACTIVE", wait(lambda: diag.get("state") == "ACTIVE", 15))
    time.sleep(3)
    r = subprocess.run(["ros2", "param", "set", "/g1_arm_bridge", "gravity_comp_scale", "0.5"], capture_output=True, text=True, timeout=30)
    check("gravity_comp_scale 0.5", "successful" in r.stdout, r.stdout.strip())
    check("scale reached", wait(lambda: abs(float(diag.get("gravity_comp_scale", -1)) - 0.5) < 1e-6, 10))
    time.sleep(4)
    check("release", call(release))
    check("back to IDLE", wait(lambda: diag.get("state") == "IDLE", 60))
    time.sleep(2)
    stop(bridge)
    time.sleep(1.5)
    for p in [rec] + ([old] if old else []):
        os.killpg(p.pid, signal.SIGINT)
    for p in [rec] + ([old] if old else []):
        check("recorder exited by itself within 15 s", wait(lambda: p.poll() is not None, 15))
    alive[0] = False
    thread.join(2)
    log = open(f"{OUT}/recorder.log").read()
    print("\n".join("      " + x for x in log.splitlines()))
    check("summary printed", "===== summary" in log and "messages on /lowcmd_dryrun:" in log and "engagement 0:" in log)
    check("full log line printed", "full log: " in log and "FAILED" not in log and "DISABLED" not in log)

    print("== /lowstate file")
    h, rows = read_gz(f"{OUT}/t_lowstate.csv.gz")
    col = {c: i for i, c in enumerate(h)}
    check("columns: time, IMU, 29 x (q, dq, tau_est)", len(h) == 17 + 87 and {"t_rx", "tick", "quat_w", "acc_z", "rpy_z", "q28", "dq28", "tau_est28"} <= set(h), f"({len(h)})")
    check("every field filled in every row", rows and all(len(x) == len(h) and "" not in x and "nan" not in x for x in rows), f"({len(rows)} rows)")
    ticks = [int(x[col["tick"]]) for x in rows]
    check("ticks strictly increasing, >= 99 % of the range present", all(b > a_ for a_, b in zip(ticks, ticks[1:])) and len(ticks) >= 0.99 * (ticks[-1] - ticks[0] + 1),
          f"({len(ticks)} of {ticks[-1] - ticks[0] + 1})")
    bad = 0
    for x, k in zip(rows, ticks):
        ok = [float(x[col[c]]) for c in ("quat_w", "gyro_x", "gyro_y", "gyro_z", "acc_x", "acc_y", "acc_z", "rpy_x", "rpy_y")] == [1.0, 0.011, 0.022, 0.033, 0.044, 0.055, 9.81, 0.001, 0.002]
        ok = ok and abs(float(x[col["rpy_z"]]) - (k % 100) * 1e-4) < 1e-8
        for i in range(29):
            ok = ok and abs(float(x[col[f"q{i}"]]) - (0.05 + i * 1e-3)) < 1e-6 and abs(float(x[col[f"dq{i}"]]) - 0.001 * (i + 1)) < 1e-6 \
                and abs(float(x[col[f"tau_est{i}"]]) - (i + (k % 1000) * 1e-3)) < 1e-5
        bad += not ok
    check("values are in the right columns and belong to the row's tick", bad == 0, f"({bad} bad rows)")
    ts = [float(x[col["t_rx"]]) for x in rows]

    print("== /lowcmd file")
    h, cmds = read_gz(f"{OUT}/t_lowcmd.csv.gz")
    col = {c: i for i, c in enumerate(h)}
    check("columns: time, state, scale, 29 x (q, dq, kp, kd, tau), 17 x tau_g", len(h) == 6 + 145 + 18 and {"state", "gravity_comp_scale", "kd28", "tau28", "tau_g28"} <= set(h), f"({len(h)})")
    check("row count == 'messages on' in the summary", f"messages on /lowcmd_dryrun: {len(cmds)}\n" in log, f"({len(cmds)} rows)")
    matched = wrong = 0
    for x in cmds:
        want = ref.get(x[col["t_src"]])
        if want is None:
            continue
        matched += 1
        for name, vals in zip(("q", "dq", "kp", "kd", "tau"), want):
            if any(abs(float(x[col[f"{name}{i}"]]) - v) > 1e-9 + 6e-7 * abs(v) for i, v in enumerate(vals)):
                wrong += 1
                break
    check("all 145 command fields equal the independent subscriber's", matched > 0.95 * len(cmds) and wrong == 0, f"({matched} matched, {wrong} differ)")
    states = list(dict.fromkeys(x[col["state"]] for x in cmds))
    check("bridge state is logged through the run", {"RAMP_IN", "ACTIVE"} <= set(states), f"({states})")
    scales = [float(x[col["gravity_comp_scale"]]) for x in cmds if x[col["gravity_comp_scale"]] != "nan"]
    check("gravity_comp_scale goes 0 -> 0.5", scales and min(scales) == 0.0 and abs(max(scales) - 0.5) < 1e-6)
    tg = [x for x in cmds if x[col["state"]] == "ACTIVE" and x[col["tau_g_t"]] != "nan"]
    check("model gravity torque is filled", tg and all(math.isfinite(float(x[col[f"tau_g{i}"]])) for x in tg for i in range(12, 29)) and any(abs(float(x[col["tau_g16"]])) > 0.05 for x in tg))
    age = sorted(float(x[col["t_rx"]]) - float(x[col["tau_g_t"]]) for x in tg)
    check("model gravity torque is fresh (median age < 0.2 s)", age and age[len(age) // 2] < 0.2, f"(median {age[len(age) // 2]:.3f} s)" if age else "")
    at_half = [x for x in tg if x[col["gravity_comp_scale"]] == "0.500000" and float(x[col["weight"]]) > 0.999]
    check("feed-forward tau == 0.5 x model torque on the arms at scale 0.5", at_half and all(abs(float(x[col[f"tau{i}"]]) - 0.5 * float(x[col[f"tau_g{i}"]])) < 0.05 for x in at_half for i in range(15, 29)), f"({len(at_half)} rows)")
    tc = [float(x[col["t_rx"]]) for x in cmds]
    import bisect
    gaps = sorted(t - ts[bisect.bisect_right(ts, t) - 1] for t in tc if ts[0] < t < ts[-1])
    check("aligned: a /lowstate row within 10 ms before 99 % of the command rows", gaps and gaps[int(0.99 * len(gaps))] < 0.010, f"(median {1e3 * gaps[len(gaps) // 2]:.1f} ms, p99 {1e3 * gaps[int(0.99 * len(gaps))]:.1f} ms)" if gaps else "")

    if old:
        print("== against the old recorder, same messages")
        strip = lambda s: [x for x in s[s.index("===== summary"):].splitlines() if not x.startswith(("diagnostics:", "csv:", "full log:", "/arm_sdk publisher"))]
        a_, b_ = strip(open(f"{OUT}/recorder_old.log").read()), strip(log)
        check("summary identical", a_ == b_, "" if a_ == b_ else "\n" + "\n".join(f"      {x}  |  {y}" for x, y in zip(a_, b_) if x != y))
        o, m_ = open(f"{OUT}/old_record.csv").read().splitlines(), open(f"{OUT}/t_record.csv").read().splitlines()
        keep = lambda ls: [",".join(x.split(",")[:19]) for x in ls]   # t, weight, cmd12..28; the measured columns are sampled per process
        check("record.csv: same header, same rows for t, weight, commands", o[0] == m_[0] and keep(o) == keep(m_), f"({len(m_) - 1} rows)")

    print("== the recorder is killed: the logger must end by itself and leave readable files")
    alive[0] = True
    thread = threading.Thread(target=spin, daemon=True); thread.start()
    rec = start("recorder_kill", [sys.executable, "-u", recorder, "--topic", "/lowcmd_dryrun", "--csv", f"{OUT}/k_record.csv"])
    time.sleep(8)
    child = [p for p in os.listdir("/proc") if p.isdigit() and os.path.exists(f"/proc/{p}/cmdline") and f"{OUT}/k\0".encode() in open(f"/proc/{p}/cmdline", "rb").read()]
    check("logger is running", len(child) == 1)
    rec.kill(); rec.wait()
    check("logger ended within 5 s", child and wait(lambda: not os.path.exists(f"/proc/{child[0]}") or open(f"/proc/{child[0]}/stat").read().rsplit(")", 1)[1].split()[0] == "Z", 5))
    _, rows = read_gz(f"{OUT}/k_lowstate.csv.gz")
    check("its /lowstate file is complete and readable", len(rows) > 500, f"({len(rows)} rows)")
finally:
    for p in procs:
        stop(p)
    alive[0] = False
    if thread:
        thread.join(2)
    rclpy.shutdown()
print("RESULT:", "ALL PASS" if not fails else f"FAILED: {fails}")
sys.exit(1 if fails else 0)
