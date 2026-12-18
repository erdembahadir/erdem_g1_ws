"""Laptop side for the real G1: robot_state_publisher + move_group + RViz + authenticated zenoh. NO bridge here: the arm bridge runs on the
Orin (docker/run_bridge_armsdk.sh) and its FollowJointTrajectory servers, /joint_states and diagnostics arrive through zenoh.
Run in `scripts/g1_shell.sh wifi`:   ros2 launch g1_moveit_config real.launch.py
The two arm controllers and the two hand controllers (hands need the bridge's hands_enabled:=true). Planning velocity limits are the bridge's cap (0.5 rad/s).
zenoh:=false is for tests against a local simulator bridge.
Also starts scripts/tools/g1_heartbeat.py: closing this launch (or the link) makes the bridge hold, see the bridge's link-loss watchdog."""
import itertools
import os

from ament_index_python.packages import PackageNotFoundError, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg

MAX_VEL = 0.5   # rad/s, = g1_arm_bridge max_joint_velocity
HAND_MAX_VEL = 0.25   # rad/s, finger joints (the bridge caps every joint at 0.5)
SCALING = 0.1   # default MoveIt velocity AND acceleration scaling on the real robot (sim launches keep joint_limits.yaml: 0.5)


def generate_launch_description():
    cfg = MoveItConfigsBuilder("g1", package_name="g1_moveit_config").planning_pipelines(pipelines=["ompl"]).to_moveit_configs()
    kinematics = cfg.robot_description_kinematics["robot_description_kinematics"]
    if any(g.get("kinematics_solver", "").startswith("pick_ik/") for g in kinematics.values()):
        try:   # without the plugin move_group starts anyway, with no IK at all
            get_package_prefix("pick_ik")
        except PackageNotFoundError:
            raise RuntimeError("kinematics.yaml uses pick_ik, which is not installed. Run: sudo apt install ros-jazzy-pick-ik   (or switch kinematics.yaml to the KDL fallback at its end)")
    for name, lim in cfg.joint_limits["robot_description_planning"]["joint_limits"].items():
        if "_hand_" in name:
            lim["max_velocity"] = HAND_MAX_VEL   # fingers: planned at most this fast whatever the scaling (g1_hand.py uses the same)
        elif lim.get("max_velocity", 0.0) > MAX_VEL:
            lim["max_velocity"] = MAX_VEL
    cfg.joint_limits["robot_description_planning"]["default_velocity_scaling_factor"] = SCALING
    cfg.joint_limits["robot_description_planning"]["default_acceleration_scaling_factor"] = SCALING
    # both hand controllers stay in the MoveIt controller list (left_hand / right_hand groups): they need the bridge started with hands_enabled:=true
    # Contacts INSIDE a hand cannot be changed by planning and would only make every start state invalid; hand-vs-body and hand-vs-arm checks stay.
    extra = ""
    for side in ("left", "right"):
        links = [f"{side}_hand_palm_link"] + [f"{side}_hand_{f}_link" for f in ("thumb_0", "thumb_1", "thumb_2", "middle_0", "middle_1", "index_0", "index_1")]
        extra += "".join(f'<disable_collisions link1="{a}" link2="{b}" reason="User"/>\n' for a, b in itertools.combinations(links, 2))
    srdf = cfg.robot_description_semantic["robot_description_semantic"]
    cfg.robot_description_semantic["robot_description_semantic"] = srdf.replace("</robot>", extra + "</robot>")
    pkg = cfg.package_path
    include = lambda f, **kw: IncludeLaunchDescription(PythonLaunchDescriptionSource(str(pkg / "launch" / f)), **kw)
    return LaunchDescription([
        DeclareBooleanLaunchArg("use_rviz", default_value=True),
        DeclareLaunchArgument("zenoh", default_value="true", description="start scripts/run_zenoh_laptop.sh (authenticated link to the Orin)"),
        ExecuteProcess(cmd=[os.path.join(os.environ.get("G1_WS", os.path.expanduser("~/erdem_g1_ws")), "scripts", "run_zenoh_laptop.sh")],
                       output="screen", condition=IfCondition(LaunchConfiguration("zenoh"))),
        ExecuteProcess(cmd=["python3", os.path.join(os.environ.get("G1_WS", os.path.expanduser("~/erdem_g1_ws")), "scripts", "tools", "g1_heartbeat.py")], output="screen"),
        include("static_virtual_joint_tfs.launch.py"),
        include("rsp.launch.py"),
        # execution duration monitoring off: the bridge may stretch a trajectory to respect its velocity cap
        Node(package="moveit_ros_move_group", executable="move_group", output="screen",
             parameters=[cfg.to_dict(), {"publish_robot_description_semantic": True,
                                         "trajectory_execution.execution_duration_monitoring": False}]),
        Node(package="rviz2", executable="rviz2", output="log", arguments=["-d", str(pkg / "config" / "real.rviz")],   # left_arm, scaling 0.1
             parameters=[cfg.robot_description, cfg.robot_description_semantic, cfg.planning_pipelines, cfg.robot_description_kinematics,
                         cfg.joint_limits], condition=IfCondition(LaunchConfiguration("use_rviz"))),
    ])
