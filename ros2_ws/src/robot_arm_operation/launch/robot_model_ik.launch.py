from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = MoveItConfigsBuilder(robot_name="robot_arm_urdf_meshes", package_name="robot_arm_moveit_config").to_moveit_configs()

    planning_node = Node(
        package="robot_arm_operation",
        executable="robot_model_ik",
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
        ],
    )

    return LaunchDescription([planning_node])