#!/usr/bin/env python3
"""READ-ONLY: print the buttons decoded from /lowstate.wireless_remote, to check the bits on the real robot before relying on the e-stop.
Subscribes only, publishes nothing. Inside the Orin container (or a sim shell):   python3 g1_remote_monitor.py      Ctrl-C to stop.
Layout: unitree_sdk2 example/g1/low_level/gamepad.hpp l.35-38 and l.14-29 (the bridge uses the same bytes: 2 bit 5 = L2, 3 bit 1 = B)."""
import time
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from unitree_hg.msg import LowState

BUTTONS = ["R1", "L1", "start", "select", "R2", "L2", "F1", "F2", "A", "B", "X", "Y", "up", "right", "down", "left"]
rclpy.init()
n = rclpy.create_node("g1_remote_monitor")
st = {"count": 0, "nonzero": 0, "last": None, "combo": 0}


def on(m):
    r = bytes(m.wireless_remote)
    word = r[2] | (r[3] << 8)
    st["count"] += 1
    st["nonzero"] += any(r)
    st["combo"] = st["combo"] + 1 if (word & 0x0220) == 0x0220 else 0
    if word != st["last"]:
        pressed = [b for i, b in enumerate(BUTTONS) if word >> i & 1]
        print(f"{time.strftime('%H:%M:%S')} bytes[0..3]={r[:4].hex(' ')}  pressed: {' + '.join(pressed) or '(none)'}", flush=True)
        st["last"] = word
    if st["combo"] == 2:
        print("         >>> L2+B on 2 consecutive samples: the bridge would STOP here", flush=True)


def status():
    note = "" if st["nonzero"] else ("   (ALL ZEROS: the remote does not reach /lowstate: the bridge e-stop would NOT work)" if st["count"] else "   (no /lowstate at all)")
    print(f"  ... {st['count']} samples in 5 s, {st['nonzero']} with remote data{note}", flush=True)
    st["count"] = st["nonzero"] = 0


n.create_subscription(LowState, "/lowstate", on, qos_profile_sensor_data)
n.create_timer(5.0, status)
try:
    rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
