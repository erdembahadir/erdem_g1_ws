#!/usr/bin/env python3
"""Full-rate passive logger (subscribes only), started by g1_armsdk_record.py --csv. Streams two gzipped CSVs, one row per message, nothing decimated:
  <prefix>_lowstate.csv.gz  t_rx, t_src, tick, mode_machine, IMU, then q, dq, tau_est of motors 0-28
  <prefix>_lowcmd.csv.gz    t_src, t_rx, mode_machine, bridge state / weight / gravity_comp_scale (latest diagnostics, 50 Hz), then q, dq, kp, kd, tau (feed-forward)
                            of motors 0-28, then the model gravity torque of motors 12-28 (latest ~/gravity_check, 10 Hz) with its receive time tau_g_t
t_rx is this host's clock at reception, the same clock in both files: join them on it. t_src is the writer's clock (for /lowstate: the robot's, not comparable).
Stops, and closes the files, when stdin closes (so it cannot outlive the recorder) or on SIGTERM. The files are flushed every second."""
import argparse, os, select, signal, struct, sys, time, zlib
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import JointState
from unitree_hg.msg import LowCmd, LowState

ap = argparse.ArgumentParser()
ap.add_argument("--topic", required=True)
ap.add_argument("--prefix", required=True)
a = ap.parse_args()
N = 29

# Both messages are fixed size, so their CDR is unpacked directly (converting them to Python objects at 500 Hz costs far more CPU). Offsets include the 4-byte CDR header.
STATE_HEAD = struct.Struct("<4x8xxBxxI13f")                         # mode_machine, tick, IMU quaternion / gyroscope / accelerometer / rpy
STATE_MOTORS, MOTOR_STATE = 76, struct.Struct("<2f4xf")              # q, dq, (ddq), tau_est of motor 0; one motor every 56 bytes
CMD_MOTORS, MOTOR_CMD = 8, struct.Struct("<5f")                      # q, dq, tau, kp, kd of motor 0; one motor every 28 bytes


def unpack_state(b):
    m = [MOTOR_STATE.unpack_from(b, STATE_MOTORS + 56 * i) for i in range(N)]
    return (*STATE_HEAD.unpack_from(b), *[x[0] for x in m], *[x[1] for x in m], *[x[2] for x in m])


def unpack_cmd(b):
    m = [MOTOR_CMD.unpack_from(b, CMD_MOTORS + 28 * i) for i in range(N)]
    return b[5], [x[k] for k in (0, 1, 3, 4, 2) for x in m]   # mode_machine; q, dq, kp, kd, tau


def layout_ok():
    s, c = LowState(), LowCmd()
    s.mode_machine, s.tick, c.mode_machine = 7, 123456, 9
    s.imu_state.quaternion = [1.0, 2.0, 3.0, 4.0]
    s.imu_state.gyroscope = [5.0, 6.0, 7.0]
    s.imu_state.accelerometer = [8.0, 9.0, 10.0]
    s.imu_state.rpy = [11.0, 12.0, 13.0]
    for i in range(N):
        ms, mc = s.motor_state[i], c.motor_cmd[i]
        ms.q, ms.dq, ms.ddq, ms.tau_est = 100.0 + i, 200.0 + i, -1.0, 300.0 + i
        mc.q, mc.dq, mc.kp, mc.kd, mc.tau = 100.0 + i, 200.0 + i, 300.0 + i, 400.0 + i, 500.0 + i
    want = lambda bases: [float(b + i) for b in bases for i in range(N)]
    return (unpack_state(bytes(serialize_message(s))) == (7, 123456, *map(float, range(1, 14)), *want((100, 200, 300)))
            and unpack_cmd(bytes(serialize_message(c))) == (9, want((100, 200, 300, 400, 500))))


if not layout_ok():
    sys.exit("full log DISABLED: the unitree_hg message layout is not the one this logger unpacks")


class Out:
    def __init__(self, suffix, header):
        self.path = f"{a.prefix}_{suffix}.csv.gz"
        self.f = open(self.path, "wb")
        self.z = zlib.compressobj(1, zlib.DEFLATED, 31)   # 31: gzip container
        self.rows, self.buf = 0, [header + "\n"]

    def row(self, line):
        self.buf.append(line)
        self.rows += 1
        if len(self.buf) >= 256:
            self.write()

    def write(self, mode=None):
        self.f.write(self.z.compress("".join(self.buf).encode()))
        self.buf.clear()
        if mode is not None:
            self.f.write(self.z.flush(mode))
            self.f.flush()


def cols(name, first=0, last=N):
    return ",".join(f"{name}{i}" for i in range(first, last))


state_out = Out("lowstate", "t_rx,t_src,tick,mode_machine,quat_w,quat_x,quat_y,quat_z,gyro_x,gyro_y,gyro_z,acc_x,acc_y,acc_z,rpy_x,rpy_y,rpy_z," + ",".join(map(cols, ("q", "dq", "tau_est"))))
cmd_out = Out("lowcmd", "t_src,t_rx,mode_machine,state,weight,gravity_comp_scale," + ",".join(map(cols, ("q", "dq", "kp", "kd", "tau"))) + ",tau_g_t," + cols("tau_g", 12))
STATE_FMT = "%.6f,%.6f,%d,%d" + ",%.7g" * (13 + 3 * N) + "\n"
CMD_FMT = "%.6f,%.6f,%d,%s" + ",%.7g" * (5 * N) + ",%s\n"
bridge = ["", ["nan"] * 17]   # "state,weight,scale" and "tau_g_t,tau_g12..28"
bridge[0], bridge[1] = ",nan,nan", "nan" + ",nan" * 17


def rx_time(info):
    return (info.get("received_timestamp") or time.time_ns()) * 1e-9


def on_state(b, info):
    v = unpack_state(b)
    state_out.row(STATE_FMT % (rx_time(info), info["source_timestamp"] * 1e-9, v[1], v[0], *v[2:]))


def on_cmd(b, info):
    mm, v = unpack_cmd(b)
    cmd_out.row(CMD_FMT % (info["source_timestamp"] * 1e-9, rx_time(info), mm, bridge[0], *v, bridge[1]))


def on_diag(m):
    d = {v.key: v.value for v in m.status[0].values}
    bridge[0] = ",".join(d.get(k, "nan") for k in ("state", "weight", "gravity_comp_scale"))


def on_gravity(m):
    bridge[1] = f"{time.time():.6f}," + ",".join("%.7g" % x for x in m.position)


try:
    os.nice(10)   # never compete with the bridge for CPU
except OSError:
    pass
signal.signal(signal.SIGINT, signal.SIG_IGN)
stopping = []
rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
signal.signal(signal.SIGTERM, lambda *_: stopping.append(True))
n = rclpy.create_node("g1_fulllog")
be = QoSProfile(depth=2000, reliability=ReliabilityPolicy.BEST_EFFORT)
n.create_subscription(LowState, "/lowstate", on_state, be, raw=True)
n.create_subscription(LowCmd, a.topic, on_cmd, be, raw=True)
n.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", on_diag, 100)
n.create_subscription(JointState, "/g1_arm_bridge/gravity_check", on_gravity, 100)
t0, check_at, flush_at, errors = time.time(), 0.0, 0.0, 0
while not stopping:
    try:
        rclpy.spin_once(n, timeout_sec=0.1)
    except RuntimeError:   # a sample can fail to be taken while its writer disappears
        errors += 1
    now = time.monotonic()
    if now >= check_at:
        check_at = now + 0.1
        if select.select([0], [], [], 0)[0] and not os.read(0, 4096):
            break
        if now >= flush_at:
            flush_at = now + 1.0
            for o in (state_out, cmd_out):
                o.write(zlib.Z_SYNC_FLUSH)
size = 0
for o in (state_out, cmd_out):
    o.write(zlib.Z_FINISH)
    o.f.close()
    size += os.path.getsize(o.path)
print(f"full log: {state_out.rows} /lowstate + {cmd_out.rows} {a.topic} rows, {size / 1e6:.1f} MB in {time.time() - t0:.0f} s ({a.prefix}_*.csv.gz)"
      + (f", {errors} receive errors" if errors else ""), flush=True)
