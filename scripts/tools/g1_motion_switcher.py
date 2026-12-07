#!/usr/bin/env python3
"""Unitree motion_switcher service, BY HAND ONLY. This is the only component of this workspace allowed to publish on /api/*, and nothing
calls it automatically. Run inside the Orin container (or a g1 shell for tests):
    python3 g1_motion_switcher.py check                      which motion mode is active (changes nothing on the robot)
    python3 g1_motion_switcher.py release --robot-supported  ReleaseMode = debug / "developer" mode. The onboard controller STOPS HOLDING THE ROBOT:
                                                             it must be fully supported (gantry), people clear.
    python3 g1_motion_switcher.py restore                    SelectMode("ai") (lab: the robot comes back in zero torque)
Every subcommand asks y/N and prints the /lowcmd publisher count and message rate before and after.
API (unitree_sdk2 include/unitree/robot/b2/motion_switcher/motion_switcher_api.hpp): service motion_switcher, CheckMode 1001, SelectMode 1002,
ReleaseMode 1003; ROS topics /api/motion_switcher/{request,response} (unitree_ros2 g1_motion_switch_client.hpp)."""
import argparse, json, sys, time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from unitree_api.msg import Request, Response
from unitree_hg.msg import LowCmd

CHECK, SELECT, RELEASE = 1001, 1002, 1003


class Switcher:
    def __init__(self):
        self.node = rclpy.create_node("g1_motion_switcher")
        self.pub = None
        self.responses = {}
        self.node.create_subscription(Response, "/api/motion_switcher/response", lambda m: self.responses.__setitem__(m.header.identity.id, m), 10)

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def lowcmd(self, label):
        got = []
        sub = self.node.create_subscription(LowCmd, "/lowcmd", lambda m: got.append(time.time()), qos_profile_sensor_data)
        self.spin(1.0)
        got.clear()
        self.spin(1.5)
        print(f"  /lowcmd {label}: {self.node.count_publishers('/lowcmd')} publisher(s), {len(got) / 1.5:.0f} messages/s", flush=True)
        self.node.destroy_subscription(sub)

    def call(self, api_id, parameter=""):
        if self.pub is None:
            self.pub = self.node.create_publisher(Request, "/api/motion_switcher/request", 1)
            end = time.time() + 5
            while self.pub.get_subscription_count() == 0 and time.time() < end:
                self.spin(0.1)
            if self.pub.get_subscription_count() == 0:
                sys.exit("no motion_switcher service is listening on /api/motion_switcher/request")
        req = Request()
        req.header.identity.id = time.monotonic_ns()
        req.header.identity.api_id = api_id
        req.parameter = parameter
        self.pub.publish(req)
        end = time.time() + 5
        while req.header.identity.id not in self.responses and time.time() < end:
            self.spin(0.05)
        r = self.responses.get(req.header.identity.id)
        if r is None:
            sys.exit(f"api {api_id}: no response within 5 s (the state of the robot is unknown: look at it, then run `check`)")
        if r.header.status.code != 0:
            sys.exit(f"api {api_id}: error code {r.header.status.code}")
        return r.data

    def check(self):
        data = json.loads(self.call(CHECK) or "{}")
        if not isinstance(data.get("name"), str):
            sys.exit(f"CheckMode returned invalid data: {data}")
        print(f"  motion mode: name={data['name']!r} form={data.get('form')!r}" + ("   (empty name = released / debug mode)" if not data["name"] else ""))
        return data["name"]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("command", choices=["check", "release", "restore"])
    ap.add_argument("--robot-supported", action="store_true", help="required for release: the robot hangs on the gantry / is fully supported")
    a = ap.parse_args()
    if a.command == "release" and not a.robot_supported:
        ap.error("release requires --robot-supported")
    if not sys.stdin.isatty():
        sys.exit("run this by hand in a terminal (it asks for confirmation)")
    rclpy.init()
    s = Switcher()
    s.spin(2.0)
    if a.command != "check" and "g1_arm_bridge" in s.node.get_node_names():
        sys.exit("g1_arm_bridge is running: stop it before changing the motion mode")
    s.lowcmd("before")
    what = {"check": "send CheckMode (read-only) on /api/motion_switcher/request", "release": "RELEASE the motion mode: the onboard controller stops holding the robot",
            "restore": 'SelectMode("ai"): the onboard controller takes over again'}[a.command]
    if input(f"About to {what}. Continue? [y/N] ").strip().lower() != "y":
        sys.exit("aborted, nothing sent")
    name = s.check()
    if a.command == "release":
        for _ in range(3):   # as the lab does it: bounded retries, verify after each
            if not name:
                break
            s.call(RELEASE)
            s.spin(1.0)
            name = s.check()
        if name:
            sys.exit(f"motion mode {name!r} still active after 3 attempts")
    elif a.command == "restore":
        s.call(SELECT, json.dumps({"name": "ai"}))
        s.spin(2.0)
        s.check()
    s.lowcmd("after")


main()
