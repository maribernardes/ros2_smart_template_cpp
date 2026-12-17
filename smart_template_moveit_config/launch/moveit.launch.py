from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, Command, FindExecutable, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    arg_robot_mode = DeclareLaunchArgument(
        "robot_mode",
        default_value="default",
        choices=["default", "calibration"],
        description="Select robot operation mode. Calibration expands joint limits.",
    )
    arg_needle_type = DeclareLaunchArgument(
        "needle_type",
        default_value="stylet",
        choices=["stylet", "smartneedle"],
        description="Select the needle model (120 mm stylet or 200 mm SmartNeedle).",
    )
    arg_show_needle_shaft = DeclareLaunchArgument(
        "show_needle_shaft",
        default_value="false",
        choices=["true", "false"],
        description="Show the nominal straight needle shaft.",
    )
    arg_zframe_config = DeclareLaunchArgument(
        "zframe_config",
        default_value="default",
        choices=["default", "test", "new", "old"],
        description="Select which Z-frame configuration to use.",
    )
    arg_use_mock_hardware = DeclareLaunchArgument(
        "use_mock_hardware",
        default_value="true",
        choices=["true", "false"],
        description="Match the robot launch hardware setting when expanding the URDF.",
    )
    arg_launch_rviz = DeclareLaunchArgument(
        "launch_rviz",
        default_value="true",
        choices=["true", "false"],
        description="Launch MoveIt RViz",
    )
    arg_description_package = DeclareLaunchArgument(
        "description_package",
        default_value="smart_template_description",
        description="Description package with robot URDF/xacro files",
    )
    arg_description_file = DeclareLaunchArgument(
        "description_file",
        default_value="smart_template.urdf.xacro",
        description="URDF/XACRO description file with the robot",
    )
    arg_name = DeclareLaunchArgument(
        "name",
        default_value="smart_template",
        description="Name of the robot system",
    )

    description_package = LaunchConfiguration("description_package")
    description_file = LaunchConfiguration("description_file")

    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution([FindPackageShare(description_package), "urdf", description_file]),
            " ",
            "name:=", LaunchConfiguration("name"),
            " ",
            "use_mock_hardware:=", LaunchConfiguration("use_mock_hardware"),
            " ",
            "robot_mode:=", LaunchConfiguration("robot_mode"),
            " ",
            "needle_type:=", LaunchConfiguration("needle_type"),
            " ",
            "show_needle_shaft:=", LaunchConfiguration("show_needle_shaft"),
            " ",
            "zframe_config:=", LaunchConfiguration("zframe_config"),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    moveit_config = (
        MoveItConfigsBuilder(
            "smart_template",
            package_name="smart_template_moveit_config",
        )
        .to_moveit_configs()
    )
    moveit_config.robot_description = robot_description

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[moveit_config.to_dict()],
    )

    moveit_rviz_file = PathJoinSubstitution(
        [FindPackageShare("smart_template_moveit_config"), "config", "moveit.rviz"]
    )

    moveit_rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", moveit_rviz_file],
        condition=IfCondition(LaunchConfiguration("launch_rviz")),
        parameters=[
            robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.joint_limits,
        ],
    )

    ld = LaunchDescription()
    ld.add_action(arg_robot_mode)
    ld.add_action(arg_needle_type)
    ld.add_action(arg_show_needle_shaft)
    ld.add_action(arg_zframe_config)
    ld.add_action(arg_use_mock_hardware)
    ld.add_action(arg_launch_rviz)
    ld.add_action(arg_description_package)
    ld.add_action(arg_description_file)
    ld.add_action(arg_name)

    ld.add_action(move_group_node)

    ld.add_action(
        TimerAction(
            period=5.0,
            actions=[moveit_rviz_node],
        )
    )

    return ld