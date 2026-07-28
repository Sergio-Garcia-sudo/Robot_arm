import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'robot_arm_urdf_meshes_description'  # Asegúrate de que coincida con el nombre en tu package.xml
    pkg_share = get_package_share_directory(pkg_name)

    # Ruta al archivo URDF
    urdf_path = os.path.join(pkg_share, 'urdf', 'robot_arm_urdf_meshes.urdf')
    rviz_config_path = os.path.join(pkg_share, 'urdf.rviz')

    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()

    # Nodo Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc}]
    )

    # Nodo Joint State Publisher GUI (barras deslizantes)
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        output='screen',
        parameters=[{'robot_description': robot_desc}] # <--- ASEGÚRATE DE INCLUIR ESTA LÍNEA
    )

    # Nodo RViz2
    rviz_args = ['-d', rviz_config_path] if os.path.exists(rviz_config_path) else []
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=rviz_args
    )

    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])