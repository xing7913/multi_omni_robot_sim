from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("multi_omni_sim")

    world_file = PathJoinSubstitution([package_share, "worlds", "twelve_robots.sdf"])
    model_path = PathJoinSubstitution([package_share, "models"])
    bridge_config = PathJoinSubstitution([package_share, "config", "bridge.yaml"])
    rviz_config = PathJoinSubstitution([package_share, "rviz", "multi_robot.rviz"])

    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true", description="Launch RViz2 alongside Gazebo"
    )
    world_arg = DeclareLaunchArgument(
        "world", default_value=world_file, description="SDF world file"
    )

    # Make model://omni_robot resolvable in both installed and source-overlay runs.
    set_model_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=[model_path, ":", EnvironmentVariable("GZ_SIM_RESOURCE_PATH", default_value="")],
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={"gz_args": ["-r ", LaunchConfiguration("world")]}.items(),
    )

    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="multi_omni_bridge",
        output="screen",
        parameters=[{"config_file": bridge_config}, {"use_sim_time": True}],
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="multi_omni_rviz",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="screen",
    )

    demo_arg = DeclareLaunchArgument("quick_demo", default_value="false")
    controller = Node(
        package="multi_omni_sim", executable="quick_demo.py", name="quick_demo",
        parameters=[PathJoinSubstitution([package_share, "config", "quick_demo.yaml"]),
                    {"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("quick_demo")), output="screen",
    )
    return LaunchDescription([demo_arg, controller, rviz_arg, world_arg, set_model_path, gazebo, bridge, rviz])
