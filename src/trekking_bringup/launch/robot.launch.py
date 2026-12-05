"""Composição do robô físico. A ponte e a missão dependem da habilitação do operador."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    enabled = LaunchConfiguration("enable_motion")
    mission = LaunchConfiguration("start_mission")
    return LaunchDescription([
        DeclareLaunchArgument("enable_motion", default_value="false",
                              description="Abre o I2C e habilita o caminho de acionamento"),
        DeclareLaunchArgument("start_mission", default_value="true",
                              description="Inicia missão e visão quando enable_motion=true"),
        DeclareLaunchArgument("max_duration_s", default_value="0.0", description="Limite de tempo em s. Zero desabilita"),
        DeclareLaunchArgument("bridge_file", default_value="bridge.json",
                              description="Arquivo de configuração I2C, relativo ao pacote ou absoluto"),
        Node(package="trekking_hardware", executable="encoder_odometry", output="screen"),
        GroupAction(condition=IfCondition(enabled), actions=[
            Node(package="trekking_hardware", executable="twist2ackermann", output="screen"),
            Node(package="trekking_hardware", executable="esp32_bridge", output="screen",
                 parameters=[{"enable_motion": True, "bridge_file": LaunchConfiguration("bridge_file")}]),
            GroupAction(condition=IfCondition(mission), actions=[
                Node(package="trekking_perception", executable="perception", output="screen"),
                Node(package="trekking_mission", executable="mission", output="screen",
                     parameters=[{"max_duration_s": ParameterValue(LaunchConfiguration("max_duration_s"),
                                                                         value_type=float)}]),
            ]),
        ]),
    ])
