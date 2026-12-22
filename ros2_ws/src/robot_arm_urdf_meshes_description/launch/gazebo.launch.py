import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'robot_arm_urdf_meshes_description'
    pkg_share = get_package_share_directory(pkg_name)
    pkg_parent_dir = os.path.dirname(pkg_share)

    # Inyectamos directamente la ruta en el entorno de Python 
    # para asegurar que todos los subprocesos (Gazebo) la reciban.
    for var in ['GZ_SIM_RESOURCE_PATH', 'IGN_GAZEBO_RESOURCE_PATH']:
        if var in os.environ:
            os.environ[var] += os.pathsep + pkg_parent_dir
        else:
            os.environ[var] = pkg_parent_dir

    urdf_path = os.path.join(pkg_share, 'urdf', 'robot_arm_urdf_meshes.urdf')

    with open(urdf_path, 'r') as infp:
        robot_desc = infp.read()

    # 1. Publicar la descripción del robot en ROS 2
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]
    )

    # 2. Iniciar el simulador Gazebo Sim con un mundo vacío
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items()
    )

    # 3. Insertar (spawn) el robot en el simulador
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'robot_arm_urdf_meshes',
            '-z', '0.0'
        ],
        output='screen'
    )

    # 4. Bridge para sincronizar el tiempo de simulación (/clock)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher,
        gazebo,
        spawn_robot,
        bridge
    ])