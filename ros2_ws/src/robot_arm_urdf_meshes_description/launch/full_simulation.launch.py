import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command  # <--- Importante para ejecutar xacro
from launch_ros.actions import Node

def generate_launch_description():
    pkg_description = 'robot_arm_urdf_meshes_description'
    pkg_moveit_config = 'robot_arm_moveit_config'

    pkg_share_desc = get_package_share_directory(pkg_description)
    pkg_share_moveit = get_package_share_directory(pkg_moveit_config)
    pkg_parent_dir = os.path.dirname(pkg_share_desc)

    # Inyectar variables de entorno para las mallas (Gazebo)
    for var in ['GZ_SIM_RESOURCE_PATH', 'IGN_GAZEBO_RESOURCE_PATH']:
        if var in os.environ:
            os.environ[var] += os.pathsep + pkg_parent_dir
        else:
            os.environ[var] = pkg_parent_dir

    # --- AQUÍ ESTÁ EL CAMBIO PRINCIPAL ---
    # Usamos Command para procesar el archivo xacro maestro que generó MoveIt.
    # Este archivo ya une internamente tu URDF de SolidWorks con tu _control.xacro
    # Nota: Verifica que el nombre 'robot_arm_urdf_meshes.urdf.xacro' coincida
    # con el archivo maestro que está dentro de la carpeta 'config/' de tu MoveIt.
    xacro_file = os.path.join(pkg_share_moveit, 'config', 'robot_arm_urdf_meshes.urdf.xacro')
    robot_desc = Command(['xacro ', xacro_file])

    # 1. Publicar la descripción del robot (Ahora recibe el xacro procesado)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]
    )

    # 2. Iniciar Gazebo Sim
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items()
    )

    # 3. Spawn del Robot en Gazebo
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'robot_arm_urdf_meshes', '-z', '0.0'],
        output='screen'
    )

    # 4. Bridge para el reloj de simulación
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # 5. Controladores de ros2_control
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    arm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['arm_controller'],
        output='screen'
    )

    # 6. Lanzar MoveGroup (el núcleo de MoveIt 2)
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_share_moveit, 'launch', 'move_group.launch.py')
        ),
        launch_arguments={'use_sim_time': 'true'}.items()
    )

    # Asegurar que los controladores se activen solo después de que el robot aparezca en Gazebo
    delay_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner, arm_controller_spawner]
        )
    )

    return LaunchDescription([
        robot_state_publisher,
        gazebo,
        spawn_robot,
        bridge,
        delay_controllers,
        move_group
    ])