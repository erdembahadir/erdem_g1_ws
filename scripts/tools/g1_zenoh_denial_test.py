#!/usr/bin/env python3
"""Zenoh allow-list test (local, two DDS domains): run with the simulator + bridge on the "orin" domain 0, the zenoh test bridges, and MoveIt on
the "laptop" domain 7 (see README). Usage: g1_zenoh_denial_test.py [laptop_domain=7] [orin_domain=0]. Inside any g1 shell.
Checks, from the laptop domain: only the allow-listed interfaces are visible; /joint_states arrives at ~100 Hz; and creating ENDPOINTS (never a
message) for every denied topic does not create a single extra endpoint on the orin domain."""
import sys, time
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from unitree_hg.msg import LowCmd, LowState, HandCmd, HandState

LAP, ORIN = (int(sys.argv[1]) if len(sys.argv) > 1 else 7), (int(sys.argv[2]) if len(sys.argv) > 2 else 0)
ok_all = True
def check(c, m):
    global ok_all; ok_all = ok_all and bool(c); print(f"  [{'PASS' if c else 'FAIL'}] {m}", flush=True)

EXEC = {}
def make(domain, name):
    ctx = Context(); rclpy.init(context=ctx, domain_id=domain); n = Node(name, context=ctx)
    ex = SingleThreadedExecutor(context=ctx); ex.add_node(n); EXEC[n] = ex; return ctx, n

def spin(nodes, s):
    e = time.time() + s
    while time.time() < e:
        for n in nodes: EXEC[n].spin_once(timeout_sec=0.01)

lctx, lap = make(LAP, "zenoh_denial_laptop"); octx, orin = make(ORIN, "zenoh_denial_orin_observer")
stamps = []
lap.create_subscription(JointState, "/joint_states", lambda m: stamps.append(time.time()), 10)
spin([lap, orin], 2.0)
print(f"== laptop domain {LAP}: what is visible")
topics = sorted(t for t, _ in lap.get_topic_names_and_types())
denied = ["/lowstate", "/lowcmd", "/arm_sdk", "/arm_sdk_dryrun", "/dex3/left/state", "/dex3/right/state", "/dex3/left/cmd", "/dex3/right/cmd", "/lf/dex3/left/state", "/lf/dex3/right/state", "/lf/lowstate", "/api"]
check("/joint_states" in topics, "/joint_states is visible")
check(not [t for t in topics if any(t == d or t.startswith(d + "/") for d in denied)], f"no denied topic is visible; topics: {[t for t in topics if t not in ('/parameter_events', '/rosout')]}")
n0 = len(stamps); spin([lap, orin], 3.0); rate = (len(stamps) - n0) / 3.0
check(rate > 90, f"/joint_states through zenoh: {rate:.0f} Hz")

print(f"== laptop creates endpoints (no message is ever sent) on every denied topic; orin domain {ORIN} must not change")
before = {t: (len(orin.get_publishers_info_by_topic(t)), len(orin.get_subscriptions_info_by_topic(t))) for t in denied}
mine = []
for t, T in (("/lowcmd", LowCmd), ("/arm_sdk", LowCmd), ("/arm_sdk_dryrun", LowCmd), ("/dex3/left/cmd", HandCmd), ("/dex3/right/cmd", HandCmd)):
    mine.append(lap.create_publisher(T, t, 10))
for t, T in (("/lowstate", LowState), ("/dex3/left/state", HandState), ("/dex3/right/state", HandState), ("/lf/dex3/left/state", HandState)):
    mine.append(lap.create_subscription(T, t, lambda m: None, 10))
spin([lap, orin], 5.0)
after = {t: (len(orin.get_publishers_info_by_topic(t)), len(orin.get_subscriptions_info_by_topic(t))) for t in denied}
check(before == after, "orin-domain publisher/subscriber counts on all denied topics unchanged: " + ", ".join(f"{t} {before[t]}" for t in ("/lowcmd", "/lowstate", "/dex3/left/cmd", "/lf/dex3/left/state")))
extra = [(t, i.node_name) for t in denied for i in orin.get_publishers_info_by_topic(t) + orin.get_subscriptions_info_by_topic(t) if "zenoh" in i.node_name]
check(not extra, f"no zenoh-bridge endpoint on any denied topic in the orin domain: {extra}")
check(sorted(i.node_name for i in orin.get_publishers_info_by_topic("/lowcmd")) == ["g1_arm_bridge"], f"/lowcmd on the orin domain still has only g1_arm_bridge: {[i.node_name for i in orin.get_publishers_info_by_topic('/lowcmd')]}")
print("RESULT:", "ALL PASS" if ok_all else "FAILED")
lap.destroy_node(); orin.destroy_node(); rclpy.shutdown(context=lctx); rclpy.shutdown(context=octx)
sys.exit(0 if ok_all else 1)
