#!/usr/bin/env python3
"""Operator heartbeat for the bridge's link-loss watchdog: std_msgs/Empty on /g1_arm_bridge/heartbeat at 10 Hz. Started by real.launch.py.
It shows that this process and the link are alive, not that a person is watching."""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Empty

rclpy.init()
n = rclpy.create_node("g1_heartbeat")
pub = n.create_publisher(Empty, "/g1_arm_bridge/heartbeat", QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
n.create_timer(0.1, lambda: pub.publish(Empty()))
try:
    rclpy.spin(n)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
