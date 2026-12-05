import os

import launch
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Paths
    gazebo_ros_pkg = get_package_share_directory('ros_gz_sim')
    robot_desc_pkg = get_package_share_directory('robot_description')
    trekking_gazebo_pkg = get_package_share_directory('trekking_gazebo')
    
    # Files
    xacro_file = os.path.join(robot_desc_pkg, 'urdf', 'robot.urdf.xacro')
    world_file = os.path.join(trekking_gazebo_pkg, 'worlds', 'trekking.sdf')
    
    # Launch arguments
    world = LaunchConfiguration('world')
    declare_world_cmd = DeclareLaunchArgument(
        'world',
        default_value=world_file,
        description='Path to world file to load into Gazebo (Mini-Cidade 13m x 9m)'
    )
    
    headless = LaunchConfiguration('headless')
    declare_headless_cmd = DeclareLaunchArgument(
        'headless',
        default_value='false',
        description='true: servidor sem interface grafica, com renderizacao sem tela'
    )

    gui_render_engine = LaunchConfiguration('gui_render_engine')
    declare_gui_engine_cmd = DeclareLaunchArgument(
        'gui_render_engine',
        default_value='ogre2',
        description='Motor de render da interface grafica (ogre ou ogre2); ogre nao mostra as texturas PBR das placas'
    )

    drive_topic = LaunchConfiguration("drive_topic")
    plugin_odom_topic = LaunchConfiguration("plugin_odom_topic")
    declare_drive = DeclareLaunchArgument("drive_topic", default_value="/cmd_vel")
    declare_odom = DeclareLaunchArgument("plugin_odom_topic", default_value="/odom")

    # Environment variables
    set_env_vars = launch.actions.AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(get_package_share_directory('robot_description'), '..')
    )
    set_models_path = launch.actions.AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(trekking_gazebo_pkg, 'models')
    )

    # Gazebo Sim
    gz_sim_launch = os.path.join(gazebo_ros_pkg, 'launch', 'gz_sim.launch.py')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={'gz_args': ['-r -v4 --render-engine ', gui_render_engine, ' ', world]}.items(),
        condition=UnlessCondition(headless)
    )
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(gz_sim_launch),
        launch_arguments={'gz_args': ['-r -s --headless-rendering -v2 ', world]}.items(),
        condition=IfCondition(headless)
    )

    # Robot State Publisher
    from launch_ros.parameter_descriptions import ParameterValue
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='both',
        parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', xacro_file]), value_type=str),
            'use_sim_time': True
        }]
    )
    
    # Spawn robot na Largada/Chegada da Mini-Cidade apontando para Oeste (-X -> yaw = pi).
    # O eixo traseiro (origem da odometria, navigation.json start_finish x = 3.50) fica wheel_base/2 = 0.0741225 m
    # atras do base_link, entao o base_link nasce em x = 3.50 - 0.0741225.
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'Margarete',
            '-x', '3.4258775',
            '-y', '4.25',
            '-z', '0.06',
            '-Y', '3.14159265'
        ],
        output='screen'
    )

    # ROS <-> Gazebo Bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/Margarete/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/Margarete/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/Margarete/realsense/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/Margarete/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/Margarete/camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
            '/Margarete/camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
        ],
        remappings=[
            ('/Margarete/realsense/imu', '/camera/imu/data'),
            ('/Margarete/cmd_vel', drive_topic),
            ('/Margarete/odom', plugin_odom_topic),
            ('/Margarete/camera/image', '/camera/color/image_raw'),
            ('/Margarete/camera/depth_image', '/camera/depth/image_raw'),
            ('/Margarete/joint_states', '/joint_states'),
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )
    
    return LaunchDescription([
        set_env_vars,
        set_models_path,
        declare_world_cmd,
        declare_headless_cmd,
        declare_gui_engine_cmd,
        declare_drive,
        declare_odom,
        gazebo,
        gazebo_headless,
        robot_state_publisher,
        spawn,
        bridge
    ])
