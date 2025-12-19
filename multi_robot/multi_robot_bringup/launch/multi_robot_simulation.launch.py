#!/usr/bin/env python3
import os
import math
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    DeclareLaunchArgument,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch.conditions import IfCondition
from launch_ros.actions import Node


# =========================
# Utility
# =========================
def quaternion_from_euler(yaw):
    qz = math.sin(yaw * 0.5)
    qw = math.cos(yaw * 0.5)
    return qz, qw


def load_sim_params(sim_param_file):
    with open(sim_param_file, "r") as f:
        data = yaml.safe_load(f)

    if "world" not in data or "robots" not in data:
        raise RuntimeError("sim_param_file must contain 'world' and 'robots'")

    print("[multi_robot] world:", data["world"]["world_path"])
    print("[multi_robot] map  :", data["world"]["map_path"])
    print("[multi_robot] robots:", [r["name"] for r in data["robots"]])

    return data["robots"], data["world"]


# =========================
# Robot helpers
# =========================
def select_rsp_launch(launch_file_dir, robot, use_sim_time):
    ext = robot["urdf_path"].split(".")[-1]

    if ext == "urdf":
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    launch_file_dir,
                    "robots_states_publishers_urdf.launch.py",
                )
            ),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "robot_namespace": robot["name"],
                "urdf_path": robot["urdf_path"],
            }.items(),
        )
    else:
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    launch_file_dir,
                    "robots_states_publishers_xacro.launch.py",
                )
            ),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "robot_namespace": robot["name"],
                "xacro_path": robot["urdf_path"],
            }.items(),
        )


def select_spawn_launch(launch_file_dir, robot, use_sim_time):
    if robot.get("sdf_path", "") == "":
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    launch_file_dir,
                    "spawn_robots_topic.launch.py",
                )
            ),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "robot_description_topic": f'/{robot["name"]}/robot_description',
                "x_pose": TextSubstitution(text=str(robot["x_pose"])),
                "y_pose": TextSubstitution(text=str(robot["y_pose"])),
                "z_pose": TextSubstitution(text=str(robot["z_pose"])),
                "yaw": TextSubstitution(text=str(robot["yaw"])),
                "robot_name": robot["name"],
                "robot_namespace": robot["name"],
            }.items(),
        )
    else:
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    launch_file_dir,
                    "spawn_robots_sdf.launch.py",
                )
            ),
            launch_arguments={
                "use_sim_time": use_sim_time,
                "urdf_path": robot["sdf_path"],
                "x_pose": TextSubstitution(text=str(robot["x_pose"])),
                "y_pose": TextSubstitution(text=str(robot["y_pose"])),
                "z_pose": TextSubstitution(text=str(robot["z_pose"])),
                "yaw": TextSubstitution(text=str(robot["yaw"])),
                "robot_name": robot["name"],
                "robot_namespace": robot["name"],
            }.items(),
        )


# =========================
# Main executor
# =========================
def execute_multi_robot(context, *args, **kwargs):
    pkg_gazebo_ros = get_package_share_directory("gazebo_ros")
    pkg_multi_robot_nav = get_package_share_directory("multi_robot_navigation")
    pkg_bringup = get_package_share_directory("multi_robot_bringup")

    launch_utils_dir = os.path.join(pkg_bringup, "launch", "utils")

    use_sim_time = LaunchConfiguration("use_sim_time")
    navigation = LaunchConfiguration("navigation")
    gui = LaunchConfiguration("gui")

    sim_param_file = LaunchConfiguration("sim_param_file").perform(context)

    robots, world = load_sim_params(sim_param_file)

    nodes = []

    # =========================
    # Gazebo
    # =========================
    nodes.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, "launch", "gzserver.launch.py")
            ),
            launch_arguments={"world": world["world_path"]}.items(),
        )
    )

    nodes.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_gazebo_ros, "launch", "gzclient.launch.py")
            ),
            condition=IfCondition(gui),
        )
    )

    # =========================
    # Map server (ONLY ONCE)
    # =========================
    nodes.append(
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[
                {
                    "yaml_filename": world["map_path"],
                    "use_sim_time": True,
                }
            ],
        )
    )

    nodes.append(
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_map_server",
            output="screen",
            parameters=[
                {
                    "use_sim_time": True,
                    "autostart": True,
                    "node_names": ["map_server"],
                }
            ],
        )
    )

    # =========================
    # Robots
    # =========================
    for robot in robots:
        if robot.get("urdf_path", ""):
            nodes.append(
                select_rsp_launch(launch_utils_dir, robot, use_sim_time)
            )

        nodes.append(
            select_spawn_launch(launch_utils_dir, robot, use_sim_time)
        )

        # Nav2 per robot
        nodes.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        pkg_multi_robot_nav,
                        "launch",
                        "multi_navigation.launch.py",
                    )
                ),
                launch_arguments={
                    "use_sim_time": use_sim_time,
                    "robot_namespace": f'/{robot["name"]}',
                    "nav_params_file": robot["nav_param_path"],
                }.items(),
                condition=IfCondition(navigation),
            )
        )

    return nodes


# =========================
# LaunchDescription
# =========================
def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time", default_value="true"
            ),
            DeclareLaunchArgument(
                "navigation", default_value="false"
            ),
            DeclareLaunchArgument(
                "sim_param_file", default_value=""
            ),
            DeclareLaunchArgument(
                "gui", default_value="true"
            ),
            OpaqueFunction(function=execute_multi_robot),
        ]
    )
