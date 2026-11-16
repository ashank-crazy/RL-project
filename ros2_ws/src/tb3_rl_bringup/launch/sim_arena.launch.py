"""Gazebo Classic (ROS 2 Humble) arena with a TurtleBot3 and a goal marker.

    export TURTLEBOT3_MODEL=waffle_pi
    ros2 launch tb3_rl_bringup sim_arena.launch.py                 # with GUI
    ros2 launch tb3_rl_bringup sim_arena.launch.py gui:=false      # headless (training)
    ros2 launch tb3_rl_bringup sim_arena.launch.py world:=arena_fast.world   # run faster than real time

The world loads libgazebo_ros_state.so so the robot server can teleport entities via
/gazebo/set_entity_state. The robot entity is named after $TURTLEBOT3_MODEL.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory("tb3_rl_bringup")
    tb3_gazebo = get_package_share_directory("turtlebot3_gazebo")
    gazebo_ros = get_package_share_directory("gazebo_ros")

    world = LaunchConfiguration("world")
    gui = LaunchConfiguration("gui")
    x_pose = LaunchConfiguration("x_pose")
    y_pose = LaunchConfiguration("y_pose")

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzserver.launch.py")),
        launch_arguments={
            "world": PathJoinSubstitution([pkg, "worlds", world]),
            "verbose": "false",
        }.items(),
    )
    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gzclient.launch.py")),
        condition=IfCondition(gui),
    )
    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3_gazebo, "launch", "robot_state_publisher.launch.py")),
        launch_arguments={"use_sim_time": "true"}.items(),
    )
    spawn_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(tb3_gazebo, "launch", "spawn_turtlebot3.launch.py")),
        launch_arguments={"x_pose": x_pose, "y_pose": y_pose}.items(),
    )
    spawn_goal = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        name="spawn_goal_marker",
        arguments=[
            "-entity", "goal_marker",
            "-file", os.path.join(pkg, "models", "goal_marker", "model.sdf"),
            "-x", "1.0", "-y", "1.0", "-z", "0.0",
        ],
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="arena.world", description="file in tb3_rl_bringup/worlds"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("x_pose", default_value="0.0"),
        DeclareLaunchArgument("y_pose", default_value="0.0"),
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_robot,
        spawn_goal,
    ])
