from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    TimerAction,
    ExecuteProcess,
    RegisterEventHandler,
)
from launch.substitutions import (
    LaunchConfiguration,
    Command,
    PathJoinSubstitution,
    FindExecutable,
)
from launch.event_handlers import OnProcessStart

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time", default="false")

    # --- packages & paths ---
    description_pkg = FindPackageShare("my_robot_description")
    bringup_pkg = FindPackageShare("my_robot_bringup")

    xacro_file = PathJoinSubstitution(
        [description_pkg, "urdf", "my_robot.urdf.xacro"]
    )

    controllers_yaml = PathJoinSubstitution(
        [bringup_pkg, "config", "my_robot_controllers.yaml"]
    )

    # --- robot_description from xacro ---
    robot_description = ParameterValue(
        Command([
            FindExecutable(name="xacro"),
            " ",
            xacro_file,
        ]),
        value_type=str,
    )

    # --- robot_state_publisher ---
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "use_sim_time": use_sim_time,
            "robot_description": robot_description,
        }],
        output="both",
    )

    # --- ros2_control_node (Maxon + Fastech + controllers config) ---
    ros2_control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            controllers_yaml,  # your my_robot_controllers.yaml
            {"robot_description": robot_description},
        ],
        output="both",
    )

    # --- After controller_manager starts, load + activate controllers via CLI ---
    load_and_activate_controllers = RegisterEventHandler(
        OnProcessStart(
            target_action=ros2_control_node,
            on_start=[
                # wait a bit so hardware init finishes (Fastech takes ~3s)
                TimerAction(
                    period=5.0,
                    actions=[
                        # 1) joint_state_broadcaster
                        ExecuteProcess(
                            cmd=[
                                "ros2", "control", "load_controller",
                                "--set-state", "active",
                                "--controller-manager", "/controller_manager",
                                "joint_state_broadcaster",
                            ],
                            output="screen",
                        ),
                        # 2) diff drive (Maxon base)
                        ExecuteProcess(
                            cmd=[
                                "ros2", "control", "load_controller",
                                "--set-state", "active",
                                "--controller-manager", "/controller_manager",
                                "diff_drive_controller",
                            ],
                            output="screen",
                        ),
                        # 3) Fastech X
                        ExecuteProcess(
                            cmd=[
                                "ros2", "control", "load_controller",
                                "--set-state", "active",
                                "--controller-manager", "/controller_manager",
                                "x_axis_controller",
                            ],
                            output="screen",
                        ),
                        # 4) Fastech Y
                        ExecuteProcess(
                            cmd=[
                                "ros2", "control", "load_controller",
                                "--set-state", "active",
                                "--controller-manager", "/controller_manager",
                                "y_axis_controller",
                            ],
                            output="screen",
                        ),
                        # 5) Fastech Z
                        ExecuteProcess(
                            cmd=[
                                "ros2", "control", "load_controller",
                                "--set-state", "active",
                                "--controller-manager", "/controller_manager",
                                "z_axis_controller",
                            ],
                            output="screen",
                        ),
                    ],
                )
            ],
        )
    )

    # --- Teleop GUI (unchanged) ---
    teleop_gui = Node(
        package="maxon_hardware",
        executable="teleop_pyqt_buttons.py",
        output="screen",
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use simulation clock if true",
        ),
        robot_state_publisher_node,
        ros2_control_node,
        load_and_activate_controllers,
        teleop_gui,
    ])
