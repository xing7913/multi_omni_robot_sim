from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, OpaqueFunction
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

    headless_arg = DeclareLaunchArgument("headless", default_value="false", choices=["true", "false"])
    gui_arg = DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"])
    software_arg = DeclareLaunchArgument("software_rendering", default_value="false", choices=["true", "false"])
    engine_arg = DeclareLaunchArgument("render_engine", default_value="ogre2", choices=["ogre", "ogre2"])
    def start_gazebo(context):
        args = "-r -v 3 "
        actions = []
        if LaunchConfiguration("software_rendering").perform(context) == "true":
            actions += [SetEnvironmentVariable("LIBGL_ALWAYS_SOFTWARE", "1"),
                        SetEnvironmentVariable("QT_QPA_PLATFORM", "xcb")]
        if (LaunchConfiguration("headless").perform(context) == "true" or
                LaunchConfiguration("gui").perform(context) == "false"):
            args += "-s "
        else:
            args += "--render-engine " + LaunchConfiguration("render_engine").perform(context) + " "
        actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])
        ),
        launch_arguments={"gz_args": [args, LaunchConfiguration("world")]}.items(),
        ))
        return actions

    gazebo = OpaqueFunction(function=start_gazebo)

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

    display = Node(
        package="multi_omni_sim", executable="fleet_display.py",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("rviz")), output="screen",
    )

    demo_arg = DeclareLaunchArgument("quick_demo", default_value="false")
    controller = Node(
        package="multi_omni_sim", executable="quick_demo.py", name="quick_demo",
        parameters=[PathJoinSubstitution([package_share, "config", "quick_demo.yaml"]),
                    {"use_sim_time": True}],
        condition=IfCondition(LaunchConfiguration("quick_demo")), output="screen",
    )
    return LaunchDescription([demo_arg, rviz_arg, world_arg, headless_arg, gui_arg, software_arg, engine_arg,
                              set_model_path, gazebo, bridge, controller, display, rviz])
