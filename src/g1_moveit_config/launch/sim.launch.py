"""MoveIt + RViz driving the G1 in the MuJoCo simulator through g1_arm_bridge (no mock hardware).

Start the simulator first (scripts/run_sim.sh, elastic band attached), then in a g1_shell.sh sim shell:
    ros2 launch g1_moveit_config sim.launch.py
Joint states come from the bridge (/lowstate + Dex3 hand source). Wall time (no use_sim_time).
Never run another /lowcmd publisher at the same time as the bridge.
"""
from launch import LaunchDescription
from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launch_utils import DeclareBooleanLaunchArg


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("g1", package_name="g1_moveit_config")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )
    pkg = moveit_config.package_path
    ld = LaunchDescription()
    ld.add_action(DeclareBooleanLaunchArg("use_rviz", default_value=True))
    ld.add_action(DeclareLaunchArgument("sim_hands", default_value="dex3",
                                        description="dex3: simulator runs scene_29dof_dex3 (Dex3 over rt/dex3/*): hand_state_source topic, gravity model = Dex3 URDF. "
                                                    "rubber: original scene_29dof (no hand simulation): command_echo, no-hand gravity model"))
    ld.add_action(DeclareLaunchArgument("output_mode", default_value="lowcmd",
                                        description="lowcmd (default) | arm_sdk (needs run_sim.sh -a 1) | none (observer: /joint_states only, no command publishers, no action servers; MoveIt cannot execute)"))
    ld.add_action(DeclareLaunchArgument("hand_state_source", default_value="auto",
                                        description="auto (follows sim_hands), command_echo (hand state = commanded q) or topic (/lf/dex3/*/state)"))
    ld.add_action(DeclareLaunchArgument("dry_run", default_value="false", description="arm_sdk: publish /arm_sdk_dryrun instead of /arm_sdk"))
    ld.add_action(DeclareBooleanLaunchArg("start_moveit", default_value=True))   # false: bridge only (the Orin / "orin side" of the zenoh test)
    ld.add_action(DeclareBooleanLaunchArg("start_bridge", default_value=True))   # false: MoveIt only (the laptop side of the zenoh test)
    for f in ("static_virtual_joint_tfs", "rsp", "move_group"):
        ld.add_action(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(pkg / "launch" / f"{f}.launch.py")),
                                               condition=IfCondition(LaunchConfiguration("start_moveit"))))
    ld.add_action(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(pkg / "launch" / "moveit_rviz.launch.py")),
                                           condition=IfCondition(PythonExpression(["'", LaunchConfiguration("use_rviz"), "' == 'True' and '", LaunchConfiguration("start_moveit"), "' == 'True'"]))))
    ld.add_action(DeclareLaunchArgument("arm_kp", default_value="50.0", description="kp of body motors 15-28 (arms); example value 50"))
    ld.add_action(DeclareLaunchArgument("arm_kd", default_value="1.0", description="kd of body motors 15-28 (arms); example value 1.0"))

    ld.add_action(DeclareLaunchArgument("gravity_comp", default_value="true", description="model-based gravity feed-forward tau on waist + arms"))
    ld.add_action(DeclareLaunchArgument("gravity_comp_scale", default_value="1.0", description="0.0-1.0 scale of the feed-forward torque"))
    ld.add_action(DeclareLaunchArgument("gravity_comp_waist", default_value="true", description="include waist joints 12-14 in the gravity compensation"))

    ld.add_action(DeclareLaunchArgument("gravity_model", default_value="auto",
                                        description="URDF (g1_description/urdf/<name>.urdf) for the gravity model: auto (follows sim_hands), g1_29dof = G1 without hands (rubber scene); "
                                                    "g1_29dof_with_hand or robot_description = the model with Dex3 hands (real robot)"))
    ld.add_action(DeclareLaunchArgument("goal_tolerance", default_value="0.03", description="default goal tolerance of the bridge [rad]"))

    def bridge(context):
        if LaunchConfiguration("start_bridge").perform(context).lower() != "true":
            return []
        hands = LaunchConfiguration("sim_hands").perform(context)
        if hands not in ("dex3", "rubber"):
            raise RuntimeError("sim_hands must be dex3 or rubber")
        gm = LaunchConfiguration("gravity_model").perform(context)
        if gm == "auto":
            gm = "robot_description" if hands == "dex3" else "g1_29dof"
        hss = LaunchConfiguration("hand_state_source").perform(context)
        if hss == "auto":
            hss = "topic" if hands == "dex3" else "command_echo"
        gm_xml = ""
        if gm != "robot_description":
            with open(get_package_share_directory("g1_description") + f"/urdf/{gm}.urdf") as f:
                gm_xml = f.read()
        # gains: motors 0-12 kp 100, 13-14 kp 50 (waist roll/pitch), 15-28 arms (arm_kp), kd 1.0 (unitree_ros2 g1_low_level_example)
        kp = [100.0] * 13 + [50.0] * 2 + [float(LaunchConfiguration("arm_kp").perform(context))] * 14
        kd = [1.0] * 15 + [float(LaunchConfiguration("arm_kd").perform(context))] * 14
        if LaunchConfiguration("output_mode").perform(context) == "arm_sdk":   # node defaults: kp 60 / kd 1.5, no gravity comp, hands off
            return [Node(package="g1_arm_bridge", executable="g1_arm_bridge", output="screen", sigterm_timeout="15",
                         parameters=[moveit_config.robot_description,
                                     {"output_mode": "arm_sdk", "dry_run": LaunchConfiguration("dry_run").perform(context).lower() == "true",
                                      "hand_state_source": hss, "hand_state_topic_left": "/lf/dex3/left/state", "hand_state_topic_right": "/lf/dex3/right/state"}])]
        return [Node(package="g1_arm_bridge", executable="g1_arm_bridge", output="screen",
                     parameters=[moveit_config.robot_description,
                                 {"lowcmd_profile": "sim", "hand_state_source": hss, "output_mode": LaunchConfiguration("output_mode").perform(context),
                                  # the simulator publishes the Dex3 state on rt/lf/dex3/*/state (the real robot: /dex3/*/state, the bridge default)
                                  "hand_state_topic_left": "/lf/dex3/left/state", "hand_state_topic_right": "/lf/dex3/right/state",
                                  "body_kp": kp, "body_kd": kd,
                                  "gravity_comp": LaunchConfiguration("gravity_comp").perform(context).lower() == "true",
                                  "gravity_comp_scale": float(LaunchConfiguration("gravity_comp_scale").perform(context)),
                                  "gravity_comp_waist": LaunchConfiguration("gravity_comp_waist").perform(context).lower() == "true",
                                  "default_goal_tolerance": float(LaunchConfiguration("goal_tolerance").perform(context)),
                                  "gravity_model_description": gm_xml}])]

    ld.add_action(OpaqueFunction(function=bridge))
    return ld
