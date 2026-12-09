import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import FindExecutable
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def load_file(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    with open(os.path.join(package_path, file_path), "r") as file:
        return file.read()


def load_yaml(package_name, file_path):
    package_path = get_package_share_directory(package_name)
    with open(os.path.join(package_path, file_path), "r") as file:
        return yaml.safe_load(file)

def generate_launch_description():
    robot_ip_arg = DeclareLaunchArgument(
        "robot_ip",
        default_value="192.168.1.101",
        description="IP address of the physical Meca500",
    )

    # 1. Process the URDF/Xacro
    robot_description_content = ParameterValue(
        Command([
            FindExecutable(name="xacro"), " ",
            PathJoinSubstitution([
                FindPackageShare("meca500_description"),
                "urdf",
                "meca500.urdf.xacro",
            ]),
            " robot_ip:=",
            LaunchConfiguration("robot_ip"),
        ]),
        value_type=str,
    )
    robot_description = {"robot_description": robot_description_content}

    # 2. Path to the controller parameters
    robot_controllers = PathJoinSubstitution([
        FindPackageShare("meca500_bringup"), "config", "meca500_controllers.yaml"
    ])

    # 3. Start the ROS 2 Controller Manager
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )

    # 4. Start the Robot State Publisher
    robot_state_pub_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description],
    )

    # 5. Spawn the Joint State Broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
    )

    # 6. Spawn your custom Velocity Controller
    meca_velocity_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "meca_velocity_controller",
            "--controller-manager",
            "/controller_manager",
            "--param-file",
            robot_controllers,
        ],
    )

    robot_description_semantic = {
        "robot_description_semantic": load_file(
            "meca500_moveit_config",
            "config/meca500.srdf",
        )
    }
    robot_description_kinematics = {
        "robot_description_kinematics": load_yaml(
            "meca500_moveit_config",
            "config/kinematics.yaml",
        )
    }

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
    return LaunchDescription([
        robot_ip_arg,
        control_node,
        robot_state_pub_node,
        joint_state_broadcaster_spawner,
        meca_velocity_controller_spawner,
        meca_controller_node,
    ])

    
