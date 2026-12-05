"""Composição da missão com visão, odometria e a arena do Gazebo."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from trekking_core.settings import CONFIG_DIR, load_vehicle


def generate_launch_description():
    gazebo = Path(get_package_share_directory("trekking_gazebo"))
    scenario = Path(get_package_share_directory("trekking_config")) / "config/scenarios/gazebo_default.json"
    run_mission = IfCondition(LaunchConfiguration("start_mission"))
    sim = {"use_sim_time": True}
    half_wheelbase = load_vehicle(CONFIG_DIR / "vehicle_sim.json").wheelbase_m / 2
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("start_mission", default_value="true"),
        DeclareLaunchArgument("max_duration_s", default_value="240.0"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo / "launch/spawn_robot.launch.py")),
            launch_arguments={
                "world": str(gazebo / "worlds/trekking_mission.sdf"),
                "headless": LaunchConfiguration("headless"),
                "drive_topic": "/simulation/cmd_vel",
                "plugin_odom_topic": "/simulation/plugin_odom",
            }.items(),
        ),
        Node(package="trekking_hardware", executable="encoder_odometry", output="screen",
             parameters=[sim, {"source": "joint_states", "vehicle_file": "vehicle_sim.json"}]),
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--x", str(half_wheelbase), "--frame-id", "rear_axle", "--child-frame-id", "base_link"],
             parameters=[sim]),
        Node(package="trekking_tools", executable="sim_watchdog", output="screen", parameters=[sim]),
        Node(package="trekking_perception", executable="perception", output="screen", condition=run_mission,
             parameters=[sim, {"camera_source": "ros"}]),
        Node(package="trekking_mission", executable="mission", output="screen", condition=run_mission,
             parameters=[sim, {"max_duration_s": ParameterValue(LaunchConfiguration("max_duration_s"),
                                                                 value_type=float)}]),
        Node(package="trekking_tools", executable="traffic_sequence", output="screen", condition=run_mission,
             parameters=[sim, {"scenario_file": str(scenario)}]),
    ])
