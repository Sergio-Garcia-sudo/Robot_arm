from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():

    moveit_config = (
        MoveItConfigsBuilder(robot_name="robot_arm_urdf_meshes", package_name="robot_arm_moveit_config")
        .robot_description(file_path="config/robot_arm_urdf_meshes.urdf.xacro")
        .robot_description_semantic(file_path="config/robot_arm_urdf_meshes.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .robot_description_kinematics(file_path="config/kinematics.yaml")
        .to_moveit_configs()
    )

    return LaunchDescription(
        [
            Node(
                package="robot_arm_operation",
                executable="motion_planning_service",
                name="motion_planning_service",
                output="screen",
                parameters=[moveit_config.to_dict()],
            )
        ]
    )