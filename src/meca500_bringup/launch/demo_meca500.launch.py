import os
from ament_index_python import get_package_share_directory
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def load_file(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    with open(os.path.join(package_path, file_path), "r") as file:
        return file.read()


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    with open(os.path.join(package_path, file_path), "r") as file:
        return yaml.safe_load(file)


def generate_launch_description():
    use_mock_hardware_arg = DeclareLaunchArgument(
        "use_mock_hardware",
        default_value="true",
        description="true = mock ros2_control hardware, false = the physical Meca500",
    )

    return LaunchDescription([
        use_mock_hardware_arg,
        OpaqueFunction(function=launch_setup),
    ])


def launch_setup(context):
    use_mock_hardware = LaunchConfiguration("use_mock_hardware").perform(context).lower() == "true"
    if use_mock_hardware:
        controller_name = "meca_position_controller"
        controller_package = "meca500_moveit_config"
        ros2_controllers_file = "ros2_controllers_sim.yaml"
        moveit_controllers_file = "moveit_controllers_sim.yaml"
    else:
        controller_name = "meca_velocity_controller"
        controller_package = "meca500_bringup"
        ros2_controllers_file = "meca500_controllers.yaml"
        moveit_controllers_file = "moveit_controllers.yaml"

    robot_description_content = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ",
            PathJoinSubstitution([
                FindPackageShare("meca500_description"), "urdf", "meca500.urdf.xacro"
            ]),
            " use_mock_hardware:=", LaunchConfiguration("use_mock_hardware"),
        ]),
        value_type=str,
    )
    robot_description = {"robot_description": robot_description_content}
    ros2_controllers = PathJoinSubstitution([
        FindPackageShare(controller_package), "config", ros2_controllers_file
    ])

    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, ros2_controllers],
        output="both",
    )
    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )
    controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            controller_name,
            "--controller-manager", "/controller_manager",
            "--param-file", ros2_controllers,
        ],
    )

    robot_description_semantic = {
        "robot_description_semantic": load_file("meca500_moveit_config", "config/meca500.srdf")
    }
    robot_description_kinematics = {
        "robot_description_kinematics": load_yaml("meca500_moveit_config", "config/kinematics.yaml")
    }
    robot_description_planning = {
        "robot_description_planning": load_yaml("meca500_moveit_config", "config/joint_limits.yaml")
    }
    planning_pipeline = {
        "planning_pipelines": ["ompl"],
        "default_planning_pipeline": "ompl",
        "ompl": load_yaml("meca500_moveit_config", "config/ompl_planning.yaml"),
    }
    controllers_yaml = load_yaml(
        "meca500_moveit_config", f"config/{moveit_controllers_file}"
    )
    moveit_controllers = {
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": controllers_yaml["moveit_simple_controller_manager"],
    }
    run_move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
            robot_description_planning,
            planning_pipeline,
            moveit_controllers,
        ],
    )
    meca_controller_node = Node(
        package="meca_controller",
        executable="meca_controller",
        name="meca_pose_goal_node",
        output="screen",
        parameters=[
            robot_description,
            robot_description_semantic,
            robot_description_kinematics,
        ],
    )
    delayed_meca_controller = RegisterEventHandler(
        OnProcessExit(
            target_action=controller_spawner,
            on_exit=[TimerAction(period=3.0, actions=[meca_controller_node])],
        )
    )

    return [
        robot_state_pub_node,
        control_node,
        joint_state_broadcaster_spawner,
        controller_spawner,
        run_move_group_node,
        delayed_meca_controller,
    ]