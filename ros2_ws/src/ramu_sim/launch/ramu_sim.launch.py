import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("ramu_sim")
    pkg_gazebo = get_package_share_directory("gazebo_ros")
    pkg_nav2 = get_package_share_directory("nav2_bringup")

    gui = LaunchConfiguration("gui")
    use_rviz = LaunchConfiguration("rviz")

    urdf_file = os.path.join(pkg, "urdf", "ramu_stage1.urdf.xacro")
    world_file = os.path.join(pkg, "worlds", "indian_apartment.world")
    nav2_params = os.path.join(pkg, "config", "nav2_omni_params.yaml")
    slam_params = os.path.join(pkg, "config", "slam_toolbox_params.yaml")
    rviz_cfg = os.path.join(pkg, "config", "ramu_rviz.rviz")

    robot_desc = ParameterValue(Command(["xacro ", urdf_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Launch Gazebo GUI"),
        DeclareLaunchArgument("rviz", default_value="true", description="Launch RViz2"),

        # 1. Gazebo Physics Simulator (Indian Apartment World)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_gazebo, "launch", "gazebo.launch.py")),
            launch_arguments={"world": world_file, "gui": gui}.items(),
        ),

        # 2. Robot State Publisher (Exact Stage-1 URDF TF Tree)
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
        ),

        # 3. Spawn Ramu Stage 1 in Living Room (-1.2, 0.0)
        Node(
            package="gazebo_ros",
            executable="spawn_entity.py",
            arguments=["-topic", "robot_description", "-entity", "ramu_stage1", "-x", "-1.2", "-y", "0.0", "-z", "0.02"],
            output="screen",
        ),

        # 4. Online Async SLAM Toolbox (live apartment mapping + map->odom TF)
        TimerAction(
            period=4.0,
            actions=[
                Node(
                    package="slam_toolbox",
                    executable="async_slam_toolbox_node",
                    name="slam_toolbox",
                    output="screen",
                    parameters=[slam_params, {"use_sim_time": True}],
                ),
            ],
        ),

        # 5. Nav2 Autonomous Navigation Stack (Holonomic 3-Wheel Omni)
        TimerAction(
            period=6.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(os.path.join(pkg_nav2, "launch", "navigation_launch.py")),
                    launch_arguments={
                        "use_sim_time": "true",
                        "params_file": nav2_params,
                    }.items(),
                ),
            ],
        ),

        # 6. Ramu Stage-1 Auto-Docking Node (/ramu/start_dock)
        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package="ramu_sim",
                    executable="auto_dock_node.py",
                    name="ramu_auto_dock",
                    output="screen",
                    parameters=[{"use_sim_time": True}],
                ),
            ],
        ),

        # 7. RViz2 Visualizer (with Nav2 Goal + Map + Costmaps + Camera + 3D Ramu)
        TimerAction(
            period=7.0,
            actions=[
                Node(
                    package="rviz2",
                    executable="rviz2",
                    name="rviz2",
                    arguments=["-d", rviz_cfg],
                    parameters=[{"use_sim_time": True}],
                    condition=IfCondition(use_rviz),
                    output="screen",
                ),
            ],
        ),
    ])
