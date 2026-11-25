#!/usr/bin/env python3
"""Sim test of g1_arm_bridge output_mode:=none. Run inside `g1_shell.sh sim` with ONLY the simulator running (no bridge stack).
The bridge is started as this script's own child (own Popen handle) with hand_state_source topic. Checks: /joint_states (43 joints, ~100 Hz)
is published, the node publishes NO command topic (/lowcmd, /arm_sdk, /dex3/*/cmd) and serves NO action, and logs the foreign-publisher listing."""
import os, signal, subprocess, sys, tempfile, time
import yaml
import rclpy
from rclpy.node import Node
from rclpy.action import get_action_server_names_and_types_by_node
from sensor_msgs.msg import JointState

ok_all = True
def check(c, m):
    global ok_all; ok_all = ok_all and bool(c); print(f"  [{'PASS' if c else 'FAIL'}] {m}", flush=True)

def sh(*a): return subprocess.check_output(a, text=True).strip()

def main():
    rclpy.init(); n = Node("none_mode_observer"); stamps = []; names = []
    n.create_subscription(JointState, "/joint_states", lambda m: (stamps.append(time.time()), names.append(len(m.name))), 10)
    urdf = sh("xacro", sh("ros2", "pkg", "prefix", "g1_moveit_config") + "/share/g1_moveit_config/config/g1.urdf.xacro")
    params = {"/**": {"ros__parameters": {"robot_description": urdf, "output_mode": "none", "hand_state_source": "topic",
                                            "hand_state_topic_left": "/lf/dex3/left/state", "hand_state_topic_right": "/lf/dex3/right/state", "gravity_comp": False}}}
    yp = tempfile.mkstemp(suffix=".yaml")[1]; yaml.safe_dump(params, open(yp, "w"))
    log = tempfile.TemporaryFile(mode="w+")
    exe = sh("ros2", "pkg", "prefix", "g1_arm_bridge") + "/lib/g1_arm_bridge/g1_arm_bridge"
    p = subprocess.Popen([exe, "--ros-args", "--params-file", yp], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    try:
        t0 = time.time()
        while time.time() - t0 < 6: rclpy.spin_once(n, timeout_sec=0.05)
        n0 = len(stamps); t1 = time.time()
        while time.time() - t1 < 3: rclpy.spin_once(n, timeout_sec=0.01)
        rate = (len(stamps) - n0) / 3.0
        check(p.poll() is None, "bridge (output_mode none) is running")
        check(rate > 90 and names and set(names) == {43}, f"/joint_states: {rate:.0f} Hz, joint count {sorted(set(names))}")
        pubs = [t for t, _ in n.get_publisher_names_and_types_by_node("g1_arm_bridge", "/")]
        bad = [t for t in pubs if t in ("/lowcmd", "/arm_sdk", "/dex3/left/cmd", "/dex3/right/cmd")]
        check(not bad and "/joint_states" in pubs, f"bridge publishes {sorted(pubs)}; command topics among them: {bad}")
        for t in ("/lowcmd", "/arm_sdk", "/dex3/left/cmd", "/dex3/right/cmd"):
            check(len(n.get_publishers_info_by_topic(t)) == 0, f"no publisher at all on {t}")
        acts = get_action_server_names_and_types_by_node(n, "g1_arm_bridge", "/")
        check(not acts, f"action servers of the bridge: {acts}")
        log.seek(0); out = log.read()
        check("output_mode none" in out and "creates no command publishers" in out, "log: " + " | ".join(l.split('] ')[-1][:90] for l in out.splitlines() if 'foreign publishers' in l or 'no command' in l)[:400])
    finally:
        if p.poll() is None:
            os.killpg(p.pid, signal.SIGINT)
            try: p.wait(5)
            except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL)
        os.unlink(yp)
    print("RESULT:", "ALL PASS" if ok_all else "FAILED")
    rclpy.shutdown(); sys.exit(0 if ok_all else 1)

main()
