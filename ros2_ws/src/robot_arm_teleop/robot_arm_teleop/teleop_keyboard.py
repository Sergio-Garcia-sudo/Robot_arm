#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

# Mensajes para pose y la acción principal de MoveIt
from geometry_msgs.msg import PoseStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, PositionConstraint, OrientationConstraint

BANNER = """
=====================================================
   Control por Consola - Brazo Robótico (MoveIt 2)   
=====================================================
 Ingrese las coordenadas del End Effector relativas a 'base_link'
 Presione CTRL+C para salir.
"""

class ArmTeleopNode(Node):
    def __init__(self):
        super().__init__('robot_arm_teleop_node')
        
        # Cliente de Acción conectado a 'move_action' de MoveIt
        self._action_client = ActionClient(self, MoveGroup, 'move_action')
        
        # Nombre del grupo de planificación configurado en MoveIt (ej. 'arm' o 'arm_group')
        self.group_name = 'arm' 
        self.base_frame = 'base_link'
        self.ee_frame = 'link_6'  # Cambia por el nombre exacto del link del end effector en tu URDF

        self.get_logger().info('Esperando al servidor de acción MoveGroup...')
        if not self._action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error('El servidor de MoveIt ("move_action") no está disponible. Revisa si lanzaste MoveIt.')
            sys.exit(1)
            
        self.get_logger().info('¡Conectado exitosamente con MoveIt!')

    def send_pose_goal(self, x: float, y: float, z: float):
        """
        Construye el Goal con la Pose objetivo y se lo envía a MoveIt.
        """
        goal_msg = MoveGroup.Goal()
        
        # Configurar la solicitud de planificación
        goal_msg.request.group_name = self.group_name
        goal_msg.request.num_planning_attempts = 10
        goal_msg.request.allowed_planning_time = 5.0
        goal_msg.request.max_velocity_scaling_factor = 0.5   # Limita velocidad al 50% por seguridad
        goal_msg.request.max_acceleration_scaling_factor = 0.5 # Limita aceleración al 50%

        # Definir la Pose objetivo
        target_pose = PoseStamped()
        target_pose.header.frame_id = self.base_frame
        target_pose.header.stamp = self.get_clock().now().to_msg()
        
        target_pose.pose.position.x = x
        target_pose.pose.position.y = y
        target_pose.pose.position.z = z
        
        # Orientación por defecto (sin rotación respecto al base_frame)
        target_pose.pose.orientation.w = 1.0
        target_pose.pose.orientation.x = 0.0
        target_pose.pose.orientation.y = 0.0
        target_pose.pose.orientation.z = 0.0

        # Asignar la restricción de pose al grupo
        goal_msg.request.goal_constraints.append(
            self._construct_pose_constraint(target_pose)
        )

        # Configurar opciones de ejecución
        goal_msg.planning_options.plan_only = False  # True = Solo calcula la ruta; False = Calcula y ejecuta en el robot
        
        self.get_logger().info(f'Enviando objetivo: X={x:.3f}, Y={y:.3f}, Z={z:.3f} ...')
        
        # Enviar el objetivo de forma asíncrona
        send_goal_future = self._action_client.send_goal_async(
            goal_msg, 
            feedback_callback=self._feedback_callback
        )
        
        rclpy.spin_until_future_complete(self, send_goal_future)
        goal_handle = send_goal_future.result()

        if not goal_handle.accepted:
            self.get_logger().warn('MoveIt rechazó el objetivo enviado.')
            return

        self.get_logger().info('Objetivo aceptado por MoveIt. Planificando y ejecutando...')
        
        # Esperar a que la trayectoria termine
        result_future = goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        
        result = result_future.result().result
        
        # Evaluar el código de estado de MoveIt (1 = SUCCESS)
        if result.error_code.val == 1:
            self.get_logger().info('¡Movimiento completado con éxito!')
        else:
            self.get_logger().error(f'Falló la planificación/ejecución. Código de error: {result.error_code.val}')

    def _construct_pose_constraint(self, pose_stamped: PoseStamped) -> Constraints:
        """
        Función auxiliar para empaquetar una PoseStamped dentro de las Constraints de MoveIt.
        """
        constraints = Constraints()
        
        # Restricción de Posición
        pos_constraint = PositionConstraint()
        pos_constraint.header = pose_stamped.header
        pos_constraint.link_name = self.ee_frame
        pos_constraint.target_point_offset.x = 0.0
        pos_constraint.target_point_offset.y = 0.0
        pos_constraint.target_point_offset.z = 0.0
        pos_constraint.constraint_region.primitive_poses.append(pose_stamped.pose)
        pos_constraint.weight = 1.0
        
        constraints.position_constraints.append(pos_constraint)
        return constraints

    def _feedback_callback(self, feedback_msg):
        # Muestra el estado del procesamiento enviado por MoveIt en tiempo real
        state = feedback_msg.feedback.state
        self.get_logger().info(f'Estado MoveIt: {state}', throttle_duration_sec=2.0)


def main(args=None):
    rclpy.init(args=args)
    node = ArmTeleopNode()

    print(BANNER)
    try:
        while rclpy.ok():
            try:
                raw_input = input("\nIngrese objetivo (formato: x y z) o 'q' para salir: ")
                if raw_input.strip().lower() == 'q':
                    break
                
                coords = [float(val) for val in raw_input.strip().split()]
                if len(coords) != 3:
                    print("Error: Debe ingresar exactamente 3 números separados por espacio (ejemplo: 0.25 0.10 0.30)")
                    continue
                
                x, y, z = coords
                node.send_pose_goal(x, y, z)

            except ValueError:
                print("Error: Por favor ingrese solo números válidos.")
            except KeyboardInterrupt:
                break
                
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()