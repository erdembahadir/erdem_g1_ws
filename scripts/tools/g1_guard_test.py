#!/usr/bin/env python3
"""Integration test of the g1_arm_bridge single-publisher guard (sim only). Run inside `g1_shell.sh sim` with the simulator and ONE bridge
(scripts/run_sim.sh + scripts/run_bridge_stack.sh) already running. Every process this test starts is started and stopped through its own
Popen handle (no pkill, no pattern matching).
  A. a second bridge instance started while the first runs must refuse to start (exit code 2, fatal log) and must not disturb the first;
  B. a foreign /lowcmd publisher appearing while the bridge runs must make the bridge stop publishing /lowcmd and /dex3/*/cmd and shut down;
  C. a bridge started while a foreign publisher exists must refuse to start.
The dummy publisher only creates the publisher endpoint; it never sends a message (a LowCmd would drive the simulated robot)."""
import os, signal, subprocess, sys, tempfile, time
import rclpy
from rclpy.node import Node
from unitree_hg.msg import LowCmd, HandCmd

ok_all = True
def check(cond, msg):
    global ok_all; ok_all = ok_all and bool(cond); print(f"  [{'PASS' if cond else 'FAIL'}] {msg}", flush=True)

class T(Node):
    def __init__(self):
        super().__init__("guard_test_observer")
        self.t_low = []; self.t_hand = []
        self.create_subscription(LowCmd, "/lowcmd", lambda m: self.t_low.append(time.time()), 10)
        self.create_subscription(HandCmd, "/dex3/left/cmd", lambda m: self.t_hand.append(time.time()), 10)
    def spin(self, s):
        e = time.time() + s
        while time.time() < e: rclpy.spin_once(self, timeout_sec=0.01)
    def pubs(self, topic):
        return sorted((i.node_name for i in self.get_publishers_info_by_topic(topic)))
    def rate(self, s=1.0):
        n0 = len(self.t_low); self.spin(s); return (len(self.t_low) - n0) / s

def start_bridge(yaml_path, log):
    exe = subprocess.check_output(["ros2", "pkg", "prefix", "g1_arm_bridge"], text=True).strip() + "/lib/g1_arm_bridge/g1_arm_bridge"
    return subprocess.Popen([exe, "--ros-args", "--params-file", yaml_path], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

def stop_proc(p):
    if p.poll() is not None: return
    try: os.killpg(p.pid, signal.SIGINT)
    except ProcessLookupError: return
    try: p.wait(5)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL); p.wait(2)

def main():
    rclpy.init(); n = T(); procs = []
    # parameters for the extra bridge instances: only robot_description is required
    urdf = subprocess.check_output(["xacro", subprocess.check_output(["ros2", "pkg", "prefix", "g1_moveit_config"], text=True).strip() + "/share/g1_moveit_config/config/g1.urdf.xacro"], text=True)
    import yaml
    ypath = tempfile.mkstemp(suffix=".yaml")[1]
    yaml.safe_dump({"/**": {"ros__parameters": {"robot_description": urdf, "lowcmd_profile": "sim"}}}, open(ypath, "w"))
    try:
        n.spin(1.5)
        print("== baseline")
        check(n.pubs("/lowcmd") == ["g1_arm_bridge"], f"exactly one publisher on /lowcmd: {n.pubs('/lowcmd')}")
        r0 = n.rate(1.0); check(r0 > 450, f"/lowcmd rate {r0:.0f} Hz")

        print("== A: second bridge instance while the first runs")
        log = tempfile.TemporaryFile(mode="w+"); t0 = time.time(); p = start_bridge(ypath, log); procs.append(p)
        counts = []
        while p.poll() is None and time.time() - t0 < 12:
            n.spin(0.25); counts.append(len(n.pubs("/lowcmd")))
        rc = p.poll(); log.seek(0); out = log.read()
        check(rc == 2, f"second bridge exited with code {rc} after {time.time()-t0:.1f} s")
        check("SINGLE-PUBLISHER GUARD" in out and "other publisher: /lowcmd" in out, "fatal log names the other publisher: " + next((l.split('] ')[-1] for l in out.splitlines() if 'other publisher: /lowcmd' in l), "<missing>"))
        check("publishers on /lowcmd and /dex3" not in out, "second bridge never created its /lowcmd and /dex3 publishers")
        check(max(counts) == 1, f"publisher count on /lowcmd stayed 1 during its start-up (max {max(counts)})")
        n.spin(1.0); r1 = n.rate(1.0)
        check(n.pubs("/lowcmd") == ["g1_arm_bridge"] and r1 > 450, f"first bridge undisturbed: {n.pubs('/lowcmd')}, {r1:.0f} Hz")

        print("== B: foreign /lowcmd publisher appears while the bridge runs")
        dummy = Node("guard_test_dummy"); dpub = dummy.create_publisher(LowCmd, "/lowcmd", 10)   # endpoint only, never publishes
        t_dummy = time.time(); n.t_low.clear(); n.t_hand.clear()
        deadline = t_dummy + 5
        while time.time() < deadline and "g1_arm_bridge" in n.pubs("/lowcmd"): n.spin(0.05); rclpy.spin_once(dummy, timeout_sec=0.0)
        gone = time.time() - t_dummy
        check("g1_arm_bridge" not in n.pubs("/lowcmd"), f"bridge removed its /lowcmd publisher {gone:.2f} s after the dummy appeared (pubs now {n.pubs('/lowcmd')})")
        n.spin(1.5)
        last_low = max(n.t_low) - t_dummy if n.t_low else 0.0; last_hand = max(n.t_hand) - t_dummy if n.t_hand else 0.0
        check(not [t for t in n.t_low if t > t_dummy + 1.2] and not [t for t in n.t_hand if t > t_dummy + 1.2],
              f"no /lowcmd or /dex3/left/cmd message later than 1.2 s after the dummy (last /lowcmd at +{last_low:.2f} s, last /dex3 at +{last_hand:.2f} s)")
        check(n.pubs("/lowcmd") == ["guard_test_dummy"] and n.pubs("/dex3/left/cmd") == [], f"only the dummy remains: /lowcmd {n.pubs('/lowcmd')}, /dex3/left/cmd {n.pubs('/dex3/left/cmd')}")

        print("== C: bridge started while a foreign publisher exists")
        log = tempfile.TemporaryFile(mode="w+"); t0 = time.time(); p = start_bridge(ypath, log); procs.append(p)
        while p.poll() is None and time.time() - t0 < 12: n.spin(0.25); rclpy.spin_once(dummy, timeout_sec=0.0)
        rc = p.poll(); log.seek(0); out = log.read()
        check(rc == 2, f"bridge exited with code {rc} after {time.time()-t0:.1f} s")
        check("other publisher: /lowcmd <- node '/guard_test_dummy'" in out, "fatal log names the foreign node: " + next((l.split('] ')[-1] for l in out.splitlines() if 'other publisher: /lowcmd' in l), "<missing>"))
        dummy.destroy_node()
    finally:
        for p in procs: stop_proc(p)
        try: os.unlink(ypath)
        except OSError: pass
    print("RESULT:", "ALL PASS" if ok_all else "FAILED")
    rclpy.shutdown(); sys.exit(0 if ok_all else 1)

main()
