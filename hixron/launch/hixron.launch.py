"""HiXRoN, for a robot that already navigates with Nav2 and the local planner DWB.

    ros2 launch hixron hixron.launch.py goal_name:="the coffee machine" \\
        ontology:=/path/to/ontology.csv map_info:=/path/to/map_info.csv

Starts the node and RViz. Without the two files the node uses those of the office.
"""

import os

from ament_index_python.packages import get_package_share_directory
from hixron import duration, timing
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def start(context) -> list:
    def value(name: str, kind: type) -> ParameterValue:
        return ParameterValue(LaunchConfiguration(name), value_type=kind)

    sim_time = {"use_sim_time": value("use_sim_time", bool)}
    origin = [float(LaunchConfiguration(f"world_origin_{axis}").perform(context)) for axis in "xy"]
    names = ("timing", "representation", "duration", "goal_name", "speech_command", "ontology", "map_info",
             "robot_frame")
    rviz = os.path.join(get_package_share_directory("hixron"), "rviz", "hixron.rviz")
    return [
        Node(package="hixron", executable="hixron_node", output="screen",
             parameters=[sim_time, {"world_origin": origin}, {name: value(name, str) for name in names}]),
        Node(package="rviz2", executable="rviz2", arguments=["-d", rviz], parameters=[sim_time],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ]


def generate_launch_description() -> LaunchDescription:
    office = os.path.join(get_package_share_directory("hixron"), "data", "office")
    return LaunchDescription([
        DeclareLaunchArgument("timing", default_value=timing.AUTO, choices=timing.TIMINGS, description="level 2"),
        DeclareLaunchArgument("representation", default_value="auto", description="level 3: auto, or visual, textual, "
                              "verbal and expressive, combined with +"),
        DeclareLaunchArgument("duration", default_value=duration.AUTO, choices=duration.DURATIONS,
                              description="level 4"),
        DeclareLaunchArgument("goal_name", default_value="my goal", description="what the robot calls its goal"),
        DeclareLaunchArgument("speech_command", default_value="spd-say",
                              description="command that speaks the text it is given"),
        DeclareLaunchArgument("ontology", default_value=os.path.join(office, "ontology.csv")),
        DeclareLaunchArgument("map_info", default_value=os.path.join(office, "map_info.csv")),
        DeclareLaunchArgument("world_origin_x", default_value="9.0",
                              description="origin of the coordinates of the ontology, in the map"),
        DeclareLaunchArgument("world_origin_y", default_value="-9.0"),
        DeclareLaunchArgument("robot_frame", default_value="base_footprint"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true", description="show the explanations in RViz"),
        OpaqueFunction(function=start),
    ])
