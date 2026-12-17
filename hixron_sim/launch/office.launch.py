"""The office scenario: Gazebo, the TIAGo, Nav2, HiXRoN, and the people who block, signal and ask.

    ros2 launch hixron_sim office.launch.py
    ros2 launch hixron_sim office.launch.py timing:=human_detected representation:=verbal+expressive

The launch ends when the robot has reached the coffee machine and has explained its route.
"""

import os

import yaml
from ament_index_python.packages import get_package_share_directory
from hixron import duration, timing
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent, ExecuteProcess, IncludeLaunchDescription,
    RegisterEventHandler, SetLaunchConfiguration,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_TIME = {"use_sim_time": True}


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("hixron_sim")
    scenario_file = os.path.join(share, "config", "office.yaml")
    with open(scenario_file) as fh:
        spec = yaml.safe_load(fh)
    start = spec["start"]
    urdf = os.path.join(share, "models", "tiago_gz.urdf")
    with open(urdf) as fh:  # Gazebo finds the meshes by the name of their model, RViz by their path
        robot_description = fh.read().replace("model://", f"file://{share}/models/tiago/")
    scenario = Node(package="hixron_sim", executable="scenario", output="screen",
                    parameters=[SIM_TIME, {"scenario_file": scenario_file}])
    return LaunchDescription([
        DeclareLaunchArgument("timing", default_value=timing.AUTO, choices=timing.TIMINGS, description="when"),
        DeclareLaunchArgument("representation", default_value="auto", description="how: auto, or visual, textual, "
                              "verbal and expressive, combined with +"),
        DeclareLaunchArgument("duration", default_value=duration.AUTO, choices=duration.DURATIONS,
                              description="how long"),
        DeclareLaunchArgument("speech_command", default_value="spd-say",
                              description="command that speaks the text it is given"),
        DeclareLaunchArgument("gui", default_value="true", description="show the window of Gazebo"),
        DeclareLaunchArgument("rviz", default_value="true", description="show the explanations in RViz"),
        # Nav2 does not always end on its own when the launch stops, so it is not waited for long
        SetLaunchConfiguration("sigterm_timeout", "3"),
        SetLaunchConfiguration("sigkill_timeout", "2"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(share, "models", "tiago")),

        # the world and the robot
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", "--headless-rendering",
                            os.path.join(share, "worlds", "office.sdf")], output="screen"),
        ExecuteProcess(cmd=["gz", "sim", "-g"], condition=IfCondition(LaunchConfiguration("gui"))),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-world", spec["world"], "-name", "tiago", "-file", urdf, "-x", str(start["x"]),
                        "-y", str(start["y"]), "-z", "0.0", "-Y", str(start["yaw"])]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[SIM_TIME, {"config_file": os.path.join(share, "config", "bridge.yaml")}]),
        Node(package="hixron_sim", executable="model_poses", output="screen",
             parameters=[SIM_TIME, {"world": spec["world"]}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[SIM_TIME, {"robot_description": robot_description}]),

        # the navigation
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory("nav2_bringup"), "launch", "bringup_launch.py")),
            launch_arguments={"use_sim_time": "true", "map": os.path.join(share, "map", "map.yaml"),
                              "params_file": os.path.join(share, "config", "nav2.yaml"),
                              "use_keepout_zones": "False", "use_speed_zones": "False"}.items()),

        # the explanations and RViz
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(get_package_share_directory("hixron"), "launch", "hixron.launch.py")),
            launch_arguments={"use_sim_time": "true", "goal_name": spec["goal_name"],
                              "world_origin_x": str(-start["x"]), "world_origin_y": str(-start["y"]),
                              **{name: LaunchConfiguration(name) for name in (
                                  "timing", "representation", "duration", "speech_command", "rviz")}}.items()),

        scenario,
        RegisterEventHandler(OnProcessExit(target_action=scenario, on_exit=[EmitEvent(event=Shutdown())])),
    ])
