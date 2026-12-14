#!/usr/bin/env python3
"""Plan a named SRDF state for a planning group, show it, ask, execute exactly that plan (what RViz's Plan and Execute buttons do, scaling 0.1).
Laptop side. Used by g1_session_rehearsal.py for both_arms 'ready'.   g1_group_goal.py <group> <state>"""
import os, sys, xml.etree.ElementTree as ET
import rclpy
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import MotionPlanRequest, MoveItErrorCodes, PlanningOptions
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from g1_moveit_test import CODES, T

group, name = sys.argv[1], sys.argv[2]
srdf = get_package_share_directory("g1_moveit_config") + "/config/g1.srdf"
states = {(g.get("group"), g.get("name")): {j.get("name"): float(j.get("value")) for j in g.iter("joint")} for g in ET.parse(srdf).getroot().iter("group_state")}
target = states.get((group, name))
if target is None:   # both_arms states may be given per arm
    target = {**states[("left_arm", name)], **states[("right_arm", name)]}
rclpy.init()
node = T(); node.wait()
execute = ActionClient(node, ExecuteTrajectory, "/execute_trajectory"); execute.wait_for_server(10)


def done(f, t):
    rclpy.spin_until_future_complete(node, f, timeout_sec=t)
    return f.result()


req = MotionPlanRequest(group_name=group, num_planning_attempts=5, allowed_planning_time=5.0, max_velocity_scaling_factor=0.1, max_acceleration_scaling_factor=0.1)
req.start_state.is_diff = True
req.goal_constraints = [T.joint_goal(target)]
h = done(node.mg.send_goal_async(MoveGroup.Goal(request=req, planning_options=PlanningOptions(plan_only=True))), 20)
res = done(h.get_result_async(), 30).result
if res.error_code.val != MoveItErrorCodes.SUCCESS:
    sys.exit(f"planning failed: {CODES.get(res.error_code.val, res.error_code.val)}")
traj = res.planned_trajectory
t = traj.joint_trajectory.points[-1].time_from_start
print(f"planned {group} -> {name}: {len(traj.joint_trajectory.points)} points, {t.sec + t.nanosec * 1e-9:.1f} s")
if input("Execute? [y/N] ").strip().lower() != "y":
    sys.exit("nothing sent")
h = done(execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=traj)), 10)
code = done(h.get_result_async(), 120).result.error_code.val
print(f"executed: {CODES.get(code, code)}")
rclpy.shutdown()
sys.exit(0 if code == MoveItErrorCodes.SUCCESS else 1)
