from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_move_group_launch,
    generate_rsp_launch,
    generate_spawn_controllers_launch,
    generate_static_virtual_joint_tfs_launch,
)


def generate_launch_description():
    package_share = FindPackageShare("ur3_toolpath_sim")

    csv_file = LaunchConfiguration("csv_file")
    execute = LaunchConfiguration("execute")
    json_file = LaunchConfiguration("json_file")
    gcode_file = LaunchConfiguration("gcode_file")
    mesh_file = LaunchConfiguration("mesh_file")
    rviz_config = LaunchConfiguration("rviz_config")
    slicer_output_dir = LaunchConfiguration("slicer_output_dir")
    start_delay = LaunchConfiguration("start_delay")
    use_latest_slicer_output = LaunchConfiguration("use_latest_slicer_output")
    use_json = LaunchConfiguration("use_json")
    use_gcode = LaunchConfiguration("use_gcode")
    use_current_orientation = LaunchConfiguration("use_current_orientation")
    visualize_mesh = LaunchConfiguration("visualize_mesh")
    visualize_point_cloud = LaunchConfiguration("visualize_point_cloud")
    use_rviz = LaunchConfiguration("use_rviz")

    moveit_config = (
        MoveItConfigsBuilder("my_ur3", package_name="ur3_toolpath_sim")
        .robot_description(file_path="config/my_ur3.urdf.xacro")
        .robot_description_semantic(file_path="config/my_ur3.srdf")
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .joint_limits(file_path="config/joint_limits.yaml")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .to_moveit_configs()
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.planning_pipelines,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
        condition=IfCondition(use_rviz),
    )

    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        output="screen",
        parameters=[
            str(moveit_config.package_path / "config/ros2_controllers.yaml"),
        ],
        remappings=[
            ("/controller_manager/robot_description", "/robot_description"),
        ],
    )

    csv_executor = Node(
        package="ur3_toolpath_sim",
        executable="csv_waypoint_executor",
        name="csv_waypoint_executor",
        output="screen",
        parameters=[
            PathJoinSubstitution([package_share, "config", "csv_waypoint_executor.yaml"]),
            {
                "csv_file": csv_file,
                "json_file": json_file,
                "use_json": ParameterValue(use_json, value_type=bool),
                "gcode_file": gcode_file,
                "use_gcode": ParameterValue(use_gcode, value_type=bool),
                "execute": ParameterValue(execute, value_type=bool),
                "use_current_orientation": ParameterValue(use_current_orientation, value_type=bool),
                "slicer_output_dir": slicer_output_dir,
                "use_latest_slicer_output": ParameterValue(use_latest_slicer_output, value_type=bool),
            },
        ],
    )

    toolpath_visualizer = Node(
        package="ur3_toolpath_sim",
        executable="toolpath_visualizer",
        name="toolpath_visualizer",
        output="screen",
        parameters=[
            PathJoinSubstitution([package_share, "config", "toolpath_visualizer.yaml"]),
            {
                "publish_mesh": ParameterValue(visualize_mesh, value_type=bool),
                "publish_point_cloud": ParameterValue(visualize_point_cloud, value_type=bool),
                "mesh_file": mesh_file,
                "toolpath_file": csv_file,
                "json_file": json_file,
                "use_json": ParameterValue(use_json, value_type=bool),
                "gcode_file": gcode_file,
                "use_gcode": ParameterValue(use_gcode, value_type=bool),
                "slicer_output_dir": slicer_output_dir,
                "use_latest_slicer_output": ParameterValue(use_latest_slicer_output, value_type=bool),
            },
        ],
    )

    ld = LaunchDescription()
    ld.add_action(
            DeclareLaunchArgument(
                "csv_file",
                default_value=PathJoinSubstitution([package_share, "toolpaths", "test_path.csv"]),
                description="CSV, G-code, or NC file containing end-effector waypoints.",
            )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "json_file",
            default_value=PathJoinSubstitution([package_share, "toolpaths", "layered_sample.json"]),
            description="Layered JSON toolpath file used when use_json is true.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_json",
            default_value="false",
            description="Use json_file instead of CSV/G-code/latest slicer CSV.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "gcode_file",
            default_value=PathJoinSubstitution([package_share, "toolpaths", "slicer_sample.gcode"]),
            description="G-code file used when use_gcode is true.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_gcode",
            default_value="false",
            description="Use gcode_file instead of csv_file/latest slicer CSV.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "execute",
            default_value="false",
            description="If true, MoveIt executes each planned waypoint. If false, it only plans.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_current_orientation",
            default_value="false",
            description="Capture current tcp_link orientation at startup and use it for all waypoints.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "mesh_file",
            default_value="",
            description="Absolute path, file:// URI, or package:// URI for an STL/mesh marker.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "rviz_config",
            default_value=PathJoinSubstitution([package_share, "rviz", "moveit.rviz"]),
            description="RViz configuration file.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "slicer_output_dir",
            default_value="/home/sasg/SlicerProgram/outputs",
            description="Directory containing SlicerProgram shell_points_*.csv outputs.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_latest_slicer_output",
            default_value="false",
            description="Use the newest shell_points_*.csv from slicer_output_dir instead of csv_file.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "visualize_mesh",
            default_value="true",
            description="Publish mesh_file as an RViz Marker when mesh_file is set.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "visualize_point_cloud",
            default_value="true",
            description="Publish the selected slicer/toolpath points as a PointCloud2.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "use_rviz",
            default_value="true",
            description="Start RViz with the package-local RViz configuration.",
        )
    )
    ld.add_action(
        DeclareLaunchArgument(
            "start_delay",
            default_value="8.0",
            description="Seconds to wait before starting CSV processing, giving MoveIt time to start.",
        )
    )

    for action in generate_static_virtual_joint_tfs_launch(moveit_config).entities:
        ld.add_action(action)
    for action in generate_rsp_launch(moveit_config).entities:
        ld.add_action(action)
    for action in generate_move_group_launch(moveit_config).entities:
        ld.add_action(action)

    ld.add_action(rviz_node)
    ld.add_action(ros2_control_node)
    ld.add_action(toolpath_visualizer)

    for action in generate_spawn_controllers_launch(moveit_config).entities:
        ld.add_action(action)

    ld.add_action(TimerAction(period=start_delay, actions=[csv_executor]))
    return ld
