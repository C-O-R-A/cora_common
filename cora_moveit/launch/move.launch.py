"""
ros2 launch cora_moveit move.launch.py use_servo:=true use_moveitpy:=true
ros2 launch cora_moveit move.launch.py use_servo:=true use_moveitpy:=true gripper_path:='grippers/gripper_1/cora_ggripper_1.urdf.xacro

A launch file for running the motion planning python api tutorial
"""

import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.conditions import IfCondition
from launch.actions import DeclareLaunchArgument, ExecuteProcess, RegisterEventHandler
from launch.substitutions import LaunchConfiguration, PythonExpression, EnvironmentVariable
from moveit_configs_utils import MoveItConfigsBuilder
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.event_handlers import OnProcessExit
from cora_robot_info import load_robot_layout


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    absolute_file_path = os.path.join(package_path, file_path)

    try:
        with open(absolute_file_path, "r") as file:
            return yaml.safe_load(file)
    except (
        EnvironmentError
    ): 
        return None


def generate_launch_description():
    
    config_pkg_name = os.environ["CORA_CONFIGURATION_PACKAGE_NAME"]
    config_pkg_path = os.environ["CORA_CONFIGURATION_PACKAGE_PATH"]
    config_pkg_sub = FindPackageShare(
        config_pkg_name,
    )
    robot_layout = load_robot_layout()

    ##############
    # File Paths #
    ##############

    # Get parameters for the Servo node
    servo_yaml = load_yaml(config_pkg_name, "config/servo_parameters.yaml")
    servo_params = {"moveit_servo": servo_yaml}

    ####################
    # Launch arguments #
    ####################

    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_servo",
            default_value="false",
            description="Whether to launch servo node",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_moveitpy",
            default_value="false",
            description="Whether to launch moveitpy node",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "use_sim_time", default_value="false", description="Use sim time boolean"
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "hardware_type",
            default_value="Fake",
            description="Choose hardware type: Fake or Real or Gazebo",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "executable_name",
            default_value="moveitpy_node",
            description="Name of moveitpy executable to run",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "gripper_package",
            default_value="None",
            description="Path to ros2 control xacro for gripper",
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            "launch_rsp",
            default_value="true",
            description="Whether to launch rsp automatically",
        )
    )

    ########################
    # Launch Configuration #
    ########################

    hardware_type = LaunchConfiguration("hardware_type")
    gripper_package = LaunchConfiguration("gripper_package")
    use_sim_time = LaunchConfiguration("use_sim_time")
    servo_condition = IfCondition(LaunchConfiguration("use_servo"))
    launch_rsp = IfCondition(LaunchConfiguration("launch_rsp"))
    hardware_condition = IfCondition(
        PythonExpression(["'", hardware_type, "' != 'Gazebo'"])
    )

    #####################
    # Robot Description #
    #####################

    robot_description_content = ParameterValue(
        Command(
            [
                "xacro ",
                PathJoinSubstitution(
                    [
                        config_pkg_sub,
                        "urdf",
                        "cora.urdf.xacro",
                    ]
                ),
                " hardware_type:=",
                hardware_type,
                " gripper_package:=",
                gripper_package,
            ]
        ),
        value_type=str,
    )

    robot_description = {"robot_description": robot_description_content}

    #################
    # Moveit Config #
    #################

    # Build configs WITHOUT calling robot_description() yet
    # TODO: #2 robot_name and package_name are hardcoded, as is the
    # "cora.urdf.xacro" filename above. Both should come from a launch arg
    # defaulted off robot_layout.yaml (C-O-R-A/configurator#2).
    builder = MoveItConfigsBuilder(robot_name=robot_layout.robot.name, package_name=config_pkg_name)
    builder.robot_description_semantic(
        file_path="urdf/cora.srdf",
    )
    builder.trajectory_execution(file_path="config/moveit_controllers.yaml")
    builder.moveit_cpp(
        file_path=get_package_share_directory("cora_moveit")
        + "/config/cora_moveit.yaml"
    )

    # Override robot_description so it uses runtime Command(...)
    builder.robot_description = lambda: robot_description

    moveit_config = builder.to_moveit_configs()

    #########
    # Nodes #
    #########

    # Create a node for the selected script
    moveit_py_node = Node(
        name="moveitpy_node",
        package="cora_moveit",
        executable=LaunchConfiguration("executable_name"),
        output="both",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": use_sim_time},
        ],
        condition=IfCondition(LaunchConfiguration("use_moveitpy")),
    )

    servo_node = Node(
        package="moveit_servo",
        executable="servo_node",
        parameters=[
            servo_params,
            robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            {"use_sim_time": use_sim_time},
        ],
        output="screen",
        condition=servo_condition,
    )

    # Rviz config
    rviz_config_file = os.path.join(
        config_pkg_path,
        "config",
        "moveit.rviz",
    )

    # Rviz node
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        output="log",
        arguments=["-d", rviz_config_file],
        # prefix=['xterm -e gdb -ex run --args'],
        parameters=[
            robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": use_sim_time},
        ],
    )

    # Static Transforms
    static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_transform_publisher",
        output="log",
        arguments=[
            "--frame-id", robot_layout.frames.planning_base,
            "--child-frame-id", robot_layout.frames.base,
        ],
    )

    # Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="log",
        parameters=[robot_description, {"publish_frequency": 20.0}],
        condition=launch_rsp,
    )

    # Load controller settings as a mapping so controller_manager can forward
    # valid parameter files to dynamically loaded controllers.
    ros2_controllers_config = load_yaml(
        config_pkg_name,
        "config/ros2_controllers.yaml",
    )
    ros2_controller_manager_params = ros2_controllers_config[
        "controller_manager"
    ]["ros__parameters"]
    ros2_controllers_path = os.path.join(
        config_pkg_path,
        "config",
        "ros2_controllers.yaml",
    )

    ros2_control_node = Node(
    package="controller_manager",
    executable="ros2_control_node",
    parameters=[
        ros2_controller_manager_params,
        robot_description,
        {"use_sim_time": use_sim_time},
    ],
        output="log",
        condition=hardware_condition,
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--param-file", ros2_controllers_path],
    )

    # MoveGroupInterface
    move_group_interface = Node(
        name="move_group_test",
        package="cora_moveit_cpp",
        executable="cora_moveit_cpp",
        output="screen",
        parameters=[
            robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
    )

    nodes = [
        move_group_node,
        ros2_control_node,
        moveit_py_node,
        servo_node,
        robot_state_publisher,
        rviz_node,
        static_tf,
        joint_state_broadcaster_spawner,
    ]

    #############################
    # Event handlers and timers #
    #############################

    arm_spawner_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[arm_controller_spawner],
        )
    )

    move_group_tutorial_event_handler = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=arm_controller_spawner,
            on_exit=[move_group_interface],
        )
    )

    event_handlers = [
                        arm_spawner_event_handler, 
                        # move_group_tutorial_event_handler
                      ]

    return LaunchDescription(declared_arguments + nodes + event_handlers)
