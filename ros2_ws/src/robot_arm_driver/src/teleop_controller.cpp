#include "rclcpp/rclcpp.hpp"
#include "robot_arm_interfaces/srv/plan_path.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

using namespace std::chrono_literals;


class InteractivePlanningClient: public rclcpp::Node{
    public:
        InteractivePlanningClient() : Node("interactive_planning_client"){
            client_ = this->create_client<robot_arm_interfaces::srv::PlanPath>("PlanPath");

            angles_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/motor_angles", 10);

        }

        bool wait_for_service(std::chrono::seconds timeout = 5s){
            return client_->wait_for_service(timeout);
        }

        void send_request(double x, double y, double z, const std::string &group = "arm"){
            auto request = std::make_shared<robot_arm_interfaces::srv::PlanPath::Request>();
            request->planning_group = group;

            request->target_pose.header.frame_id = "base_link";
            request->target_pose.pose.position.x = x;
            request->target_pose.pose.position.y = y;
            request->target_pose.pose.position.z = z;

            RCLCPP_INFO(this->get_logger(), "Sending request to plan path to (%.2f, %.2f, %.2f) for group '%s'", x, y, z, group.c_str());

            auto result = client_->async_send_request(request);

            if (rclcpp::spin_until_future_complete(this->shared_from_this(), result) == rclcpp::FutureReturnCode::SUCCESS) {
                auto response = result.get();
                if (response->success) {
                    RCLCPP_INFO(this->get_logger(), "¡Éxito! Trayectoria calculada con %zu waypoints.",
                                response->trajectory.joint_trajectory.points.size());

                    execute_trajectory(response->trajectory.joint_trajectory);
                } 
                else {
                    RCLCPP_ERROR(this->get_logger(), "Fallo la planificacion: %s", response->message.c_str());
                }
            } 
            else {
                RCLCPP_ERROR(this->get_logger(), "Error de comunicación con el servicio.");
            }
        }

    private:
        void execute_trajectory(const trajectory_msgs::msg::JointTrajectory & traj) {
            if (traj.points.empty()) return;

            bool has_timestamps = (rclcpp::Duration(traj.points.back().time_from_start).seconds() > 0.001);
            const double fallback_dt = 0.1; 

            
            double total_duration = has_timestamps ? rclcpp::Duration(traj.points.back().time_from_start).seconds() : (traj.points.size() - 1) * fallback_dt;

            if (!has_timestamps) {
                RCLCPP_WARN(this->get_logger(), "No timestapms found in trajectory. Using fallback dt of %.2f seconds.", fallback_dt);
            }

            RCLCPP_INFO(this->get_logger(), "Executing trajectory for %.2f seconds", total_duration);

            auto start_time = std::chrono::steady_clock::now();
            rclcpp::WallRate loop_rate(50.0);

            while (rclcpp::ok()) {
                auto now = std::chrono::steady_clock::now();
                double elapsed_sec = std::chrono::duration<double>(now - start_time).count();

                if (elapsed_sec >= total_duration) {
                    publish_positions(traj.points.back().positions);
                    RCLCPP_INFO(this->get_logger(), "Exectution finished.");
                    break;
                }

                for (size_t i = 0; i < traj.points.size() - 1; ++i) {
                    double t1 = has_timestamps ? rclcpp::Duration(traj.points[i].time_from_start).seconds() : (i * fallback_dt);
                    double t2 = has_timestamps ? rclcpp::Duration(traj.points[i + 1].time_from_start).seconds() : ((i + 1) * fallback_dt);

                    if (elapsed_sec >= t1 && elapsed_sec <= t2) {
                        double delta_t = t2 - t1;
                        double alpha = (delta_t > 1e-6) ? (elapsed_sec - t1) / delta_t : 0.0;

                        const auto & p1 = traj.points[i];
                        const auto & p2 = traj.points[i + 1];

                        std::vector<float> interpolated_angles;
                        interpolated_angles.reserve(p1.positions.size());

                        for (size_t j = 0; j < p1.positions.size(); ++j) {
                            double q1 = p1.positions[j];
                            double q2 = p2.positions[j];
                            double q_interp = q1 + alpha * (q2 - q1);
                            interpolated_angles.push_back(static_cast<float>(q_interp));
                        }

                        publish_angles(interpolated_angles);
                        break;
                    }
                }

                loop_rate.sleep();
            }
        }

        void publish_positions(const std::vector<double> & positions) {
            std::vector<float> float_angles;
            float_angles.reserve(positions.size());
            for (double p : positions) {
                p = p * (180.0 / M_PI);
                float_angles.push_back(static_cast<float>(p));
            }
            publish_angles(float_angles);
        }

        void publish_angles(const std::vector<float> & angles) {
            auto msg = std_msgs::msg::Float32MultiArray();
            msg.data = angles;
            angles_pub_->publish(msg);
        }
        rclcpp::Client<robot_arm_interfaces::srv::PlanPath>::SharedPtr client_;
        rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr angles_pub_;
};

int main(int argc, char **argv){
    rclcpp::init(argc, argv);
    auto client_node = std::make_shared<InteractivePlanningClient>();

    if (!client_node->wait_for_service(10s)) {
        RCLCPP_ERROR(client_node->get_logger(), "Service not available");
        rclcpp::shutdown();
        return 1;
    }

    std::string input;
    while(rclcpp::ok()){
        double x, y, z;
        std::cout << "Enter target position (x y z) or 'q' to quit: ";

        std::getline(std::cin, input);
        if(input == "q" || input == "Q"){
            break;
        }

        std::istringstream iss(input);
        if(!(iss >> x >> y >> z)){
            RCLCPP_ERROR(client_node->get_logger(), "Invalid input. Please enter three numbers.");
            continue;
        }

        client_node->send_request(x, y, z);
    }

    RCLCPP_INFO(client_node->get_logger(), "Shutting down the client node.");
    rclcpp::shutdown();
    return 0;
}
