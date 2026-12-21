#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include "robot_arm_interfaces/srv/plan_path.hpp"
 
class PlanningServerNode : public rclcpp::Node {
    public:
        PlanningServerNode(const rclcpp::NodeOptions& options) : Node("planning_server_node", options) {
            service_ = this->create_service<robot_arm_interfaces::srv::PlanPath>(
                "PlanPath",
                std::bind(&PlanningServerNode::handle_plan_path_request, this, std::placeholders::_1, std::placeholders::_2));
 
            RCLCPP_INFO(this->get_logger(), "Planning server node initialized and ready to receive requests.");
        }
 
        void set_move_group(std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group) {
            this->move_group_ = move_group;
 
            // Velocidad y aceleración (fracción de los límites de joint_limits.yaml).
            // El valor por defecto de MoveIt es 0.1 (10 %), por eso las trayectorias eran tan lentas.
            move_group_->setMaxVelocityScalingFactor(0.5);
            move_group_->setMaxAccelerationScalingFactor(0.5);
 
            // Imprime los nombres de los joints en el orden de MoveIt (para el parámetro joint_names del cliente)
            std::string names;
            for (const auto &n : move_group_->getJointNames()) names += "'" + n + "' ";
            RCLCPP_INFO(this->get_logger(), "Joints del grupo: %s", names.c_str());
        }
 
    private:
        void handle_plan_path_request(const std::shared_ptr<robot_arm_interfaces::srv::PlanPath::Request> request,
                                      std::shared_ptr<robot_arm_interfaces::srv::PlanPath::Response> response) {
            RCLCPP_INFO(this->get_logger(), "Received planning request");
 
            if (!move_group_) {
                RCLCPP_ERROR(this->get_logger(), "MoveGroup no está inicializado.");
                response->success = false;
                response->message = "MoveGroup no inicializado";
                return;
            }
 
            // Si la ejecución simulada anterior sigue en curso, se detiene para planificar desde el estado actual
            move_group_->stop();
 
            move_group_->clearPoseTargets();
            move_group_->setStartStateToCurrentState();
 
            const auto &target_pose = request->target_pose.pose;
            move_group_->setPositionTarget(target_pose.position.x,
                                           target_pose.position.y,
                                           target_pose.position.z,
                                           "link_ee");
 
            moveit::planning_interface::MoveGroupInterface::Plan my_plan;
            bool success = (move_group_->plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);
 
            if (!success) {
                RCLCPP_ERROR(this->get_logger(), "Could not compute plan successfully (Position only)");
                response->success = false;
                response->message = "Could not compute plan successfully";
                return;
            }
 
            // Responder de inmediato con la trayectoria para que el ESP32 empiece ya
            response->success = true;
            response->message = "Plan calculado";
            response->trajectory = my_plan.trajectory;
 
            // Ejecutar en el controlador simulado en paralelo (no bloquea).
            // Así /joint_states se actualiza al mismo ritmo que el robot real
            // y la siguiente planificación sale desde donde quedó el robot.
            move_group_->asyncExecute(my_plan);
 
            RCLCPP_INFO(this->get_logger(), "Plan enviado (%zu puntos) y ejecución simulada iniciada.",
                        my_plan.trajectory.joint_trajectory.points.size());
        }
 
        rclcpp::Service<robot_arm_interfaces::srv::PlanPath>::SharedPtr service_;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
};
 
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
 
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
 
    auto node = std::make_shared<PlanningServerNode>(node_options);
 
    const std::string PLANNING_GROUP = "arm";
    auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node, PLANNING_GROUP);
 
    node->set_move_group(move_group);
 
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
 
    rclcpp::shutdown();
    return 0;
}