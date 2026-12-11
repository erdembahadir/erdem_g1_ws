#!/usr/bin/env python3
"""Part B driver (laptop, with real.launch.py running): engage, plan+execute both_arms -> home, -> ready and one small pose goal, release.
REFUSES unless the bridge reports dry_run true. The robot does not move, so every plan starts from the measured (resting) pose."""
import copy, os, sys, time
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from std_srvs.srv import Trigger
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from g1_moveit_test import T, named_state

rclpy.init()
t = T()
diag = {}
t.create_subscription(DiagnosticArray, "/g1_arm_bridge/diagnostics", lambda m: diag.update({v.key: v.value for v in m.status[0].values}), 10)
engage, release = t.create_client(Trigger, "/g1_arm_bridge/engage"), t.create_client(Trigger, "/g1_arm_bridge/release")


def spin(s):
    end = time.time() + s
    while time.time() < end:
        rclpy.spin_once(t, timeout_sec=0.05)


def wait_state(state, timeout):
    end = time.time() + timeout
    while time.time() < end:
        spin(0.1)
        if diag.get("state") == state:
            return True
    return False


t.wait()
spin(2.0)
if diag.get("dry_run") != "true":
    sys.exit(f"refusing: the bridge does not report dry_run=true (diagnostics: {diag.get('dry_run')!r})")
cur = dict(zip(t.js.name, t.js.position))
valid, contacts = t.is_valid(cur, "both_arms")
print(f"current state valid for planning: {valid} {contacts[:4]}")
end = time.time() + 30   # engage needs the heartbeat (real.launch.py) to have reached the bridge
while not 0 <= float(diag.get("heartbeat_age_s", -1)) < 0.5 and time.time() < end:
    spin(0.2)
print(f"heartbeat age at the bridge: {diag.get('heartbeat_age_s')} s")
print("engage:", t.call(engage, Trigger.Request()).message)
if not wait_state("ACTIVE", 8):
    sys.exit(f"not ACTIVE (state {diag.get('state')})")
fails = 0
try:
    for name in ("home", "ready"):
        fails += not t.go("both_arms", t.joint_goal(named_state("both_arms", name)), f"both_arms -> {name}")
        spin(1.0)
    now = dict(zip(t.js.name, t.js.position))
    ready = dict(now)
    ready.update(named_state("both_arms", "ready"))
    pose = copy.deepcopy(t.fk_pose("left_arm", ready))
    pose.pose.position.z += 0.03
    fails += not t.go("left_arm", t.pose_goal("left_arm", pose), "left_arm pose goal (3 cm above its 'ready' pose)")
    spin(1.0)
finally:
    print("release:", t.call(release, Trigger.Request()).message)
    print("back to IDLE:", wait_state("IDLE", 30))
print("RESULT:", "ALL PASS" if not fails else f"{fails} FAILED")
rclpy.shutdown()
