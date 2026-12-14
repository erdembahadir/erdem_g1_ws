#!/usr/bin/env python3
"""TEST STAND-IN for the robot's motion_switcher service (simulator shell only): answers CheckMode 1001 / SelectMode 1002 / ReleaseMode 1003."""
import json, os
import rclpy
from rclpy.executors import ExternalShutdownException
from unitree_api.msg import Request, Response

assert os.environ.get("G1_MODE") == "sim", "simulator shell only: this must never answer next to the real service"
rclpy.init()
n = rclpy.create_node("g1_fake_motion_switcher")
mode = ["ai"]
pub = n.create_publisher(Response, "/api/motion_switcher/response", 10)


def on(req):
    api = req.header.identity.api_id
    if api == 1003:
        mode[0] = ""
    elif api == 1002:
        mode[0] = json.loads(req.parameter)["name"]
    r = Response()
    r.header.identity = req.header.identity
    r.data = json.dumps({"form": "0", "name": mode[0]}) if api == 1001 else ""
    pub.publish(r)
    print(f"api {api}: mode now {mode[0]!r}", flush=True)


n.create_subscription(Request, "/api/motion_switcher/request", on, 10)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
