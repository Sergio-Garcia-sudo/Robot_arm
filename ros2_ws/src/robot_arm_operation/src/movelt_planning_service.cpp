#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include "robot_arm_interfaces/srv/plan_path.hpp"

class PlanningServerNode : public rclcpp::Node {
    public:
        PlanningServerNode(const rclcpp::NodeOptions& options) : Node("planning_server_node", options) {
            // Se inicializa el servicio
            service_ = this->create_service<robot_arm_interfaces::srv::PlanPath>(
                "PlanPath",
                std::bind(&PlanningServerNode::handle_plan_path_request, this, std::placeholders::_1, std::placeholders::_2));
            
            RCLCPP_INFO(this->get_logger(), "Planning server node initialized and ready to receive requests.");
        }

        // Únicamente necesitamos inyectar el move_group
        void set_move_group(std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group) {
            this->move_group_ = move_group;
        }
    
    private:
        void handle_plan_path_request(const std::shared_ptr<robot_arm_interfaces::srv::PlanPath::Request> request, 
                              std::shared_ptr<robot_arm_interfaces::srv::PlanPath::Response> response) {
            RCLCPP_INFO(this->get_logger(), "Received planning request");

            if (!move_group_) {
                RCLCPP_ERROR(this->get_logger(), "MoveGroup no está inicializado.");
                response->success = false;
                return;
            }

            move_group_->clearPoseTargets();

            geometry_msgs::msg::Pose target_pose = request->target_pose.pose;
            
            move_group_->setPositionTarget(target_pose.position.x, 
                                        target_pose.position.y, 
                                        target_pose.position.z, 
                                        "link_ee");

            moveit::planning_interface::MoveGroupInterface::Plan my_plan;
            bool success = (move_group_->plan(my_plan) == moveit::core::MoveItErrorCode::SUCCESS);

            if (success) {
                RCLCPP_INFO(this->get_logger(), "Plan computed successfully (Position only). Executing...");
                
                moveit::core::MoveItErrorCode execute_result = move_group_->execute(my_plan);

                if (execute_result == moveit::core::MoveItErrorCode::SUCCESS) {
                    response->success = true;
                    response->message = "Plan calculado y ejecutado con éxito";
                    response->trajectory = my_plan.trajectory; 
                } else {
                    RCLCPP_ERROR(this->get_logger(), "Could not execute plan successfully");
                    response->success = false;
                    response->message = "Could not execute plan successfully";
                }
            } else {
                RCLCPP_ERROR(this->get_logger(), "Could not compute plan successfully (Position only)");
                response->success = false;
                response->message = "Could not compute plan successfully";
            }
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

    // Inyectar la dependencia al nodo
    node->set_move_group(move_group);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}