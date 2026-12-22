#include "rclcpp/rclcpp.hpp"
#include "robot_arm_interfaces/srv/plan_path.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
 
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
 
using namespace std::chrono_literals;
 
static constexpr size_t NUM_JOINTS = 5;
 
class InteractivePlanningClient : public rclcpp::Node {
public:
    InteractivePlanningClient() : Node("interactive_planning_client") {
        client_ = this->create_client<robot_arm_interfaces::srv::PlanPath>("PlanPath");
        angles_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("/motor_angles", 10);
 
        // Nombres de los joints en el orden J1..J5 del ESP32.
        // Si se deja vacío, se usa el orden en que MoveIt devuelve los joints.
        this->declare_parameter<std::vector<std::string>>("joint_names", std::vector<std::string>{});
        // Debe coincidir con MAX_WAYPOINTS del ESP32
        this->declare_parameter<int>("max_waypoints", 200);
    }
 
    bool wait_for_service(std::chrono::seconds timeout = 5s) {
        return client_->wait_for_service(timeout);
    }
 
    void send_request(double x, double y, double z, const std::string &group = "arm") {
        auto request = std::make_shared<robot_arm_interfaces::srv::PlanPath::Request>();
        request->planning_group = group;
        request->target_pose.header.frame_id = "base_link";
        request->target_pose.pose.position.x = x;
        request->target_pose.pose.position.y = y;
        request->target_pose.pose.position.z = z;
 
        RCLCPP_INFO(this->get_logger(), "Planificando hacia (%.2f, %.2f, %.2f), grupo '%s'", x, y, z, group.c_str());
 
        auto result = client_->async_send_request(request);
        if (rclcpp::spin_until_future_complete(this->shared_from_this(), result) != rclcpp::FutureReturnCode::SUCCESS) {
            RCLCPP_ERROR(this->get_logger(), "Error de comunicación con el servicio.");
            return;
        }
 
        auto response = result.get();
        if (!response->success) {
            RCLCPP_ERROR(this->get_logger(), "Falló la planificación: %s", response->message.c_str());
            return;
        }
 
        RCLCPP_INFO(this->get_logger(), "Trayectoria calculada con %zu waypoints.",
                    response->trajectory.joint_trajectory.points.size());
        execute_trajectory(response->trajectory.joint_trajectory);
    }
 
private:
    // Índice de cada joint del ESP32 (J1..J5) dentro de traj.joint_names
    bool build_joint_map(const trajectory_msgs::msg::JointTrajectory &traj, std::vector<size_t> &map) {
        auto names = this->get_parameter("joint_names").as_string_array();
        map.clear();
 
        if (names.empty()) {
            if (traj.joint_names.size() < NUM_JOINTS) {
                RCLCPP_ERROR(this->get_logger(), "La trayectoria tiene %zu joints, se esperaban %zu",
                             traj.joint_names.size(), NUM_JOINTS);
                return false;
            }
            for (size_t j = 0; j < NUM_JOINTS; ++j) map.push_back(j);
            return true;
        }
 
        if (names.size() != NUM_JOINTS) {
            RCLCPP_ERROR(this->get_logger(), "El parámetro joint_names debe tener %zu nombres", NUM_JOINTS);
            return false;
        }
        for (const auto &n : names) {
            auto it = std::find(traj.joint_names.begin(), traj.joint_names.end(), n);
            if (it == traj.joint_names.end()) {
                std::string available;
                for (const auto &tn : traj.joint_names) available += "'" + tn + "' ";
                RCLCPP_ERROR(this->get_logger(), "El joint '%s' no está en la trayectoria. Joints disponibles: %s",
                             n.c_str(), available.c_str());
                return false;
            }
            map.push_back(static_cast<size_t>(it - traj.joint_names.begin()));
        }
        return true;
    }
 
    // Si hay más puntos que los que acepta el ESP32, se eligen puntos repartidos
    // (siempre el primero y el último). Los tiempos se conservan.
    std::vector<size_t> select_points(size_t total) {
        size_t max_pts = static_cast<size_t>(std::max<int64_t>(2, this->get_parameter("max_waypoints").as_int()));
        std::vector<size_t> idx;
        if (total <= max_pts) {
            for (size_t i = 0; i < total; ++i) idx.push_back(i);
            return idx;
        }
        RCLCPP_WARN(this->get_logger(), "La trayectoria tiene %zu puntos; se reduce a %zu", total, max_pts);
        for (size_t k = 0; k < max_pts; ++k) {
            idx.push_back(static_cast<size_t>(std::llround(
                static_cast<double>(k) * (total - 1) / (max_pts - 1))));
        }
        return idx;
    }
 
    void execute_trajectory(const trajectory_msgs::msg::JointTrajectory &traj) {
        if (traj.points.size() < 2) {
            RCLCPP_WARN(this->get_logger(), "Trayectoria vacía o de un solo punto, no se envía");
            return;
        }
 
        std::vector<size_t> jmap;
        if (!build_joint_map(traj, jmap)) return;
 
        double total_time = rclcpp::Duration(traj.points.back().time_from_start).seconds();
        if (total_time <= 0.0) {
            RCLCPP_ERROR(this->get_logger(), "La trayectoria no tiene tiempos (time_from_start = 0)");
            return;
        }
 
        auto idx = select_points(traj.points.size());
 
        std::vector<float> data;
        data.reserve(1 + idx.size() * (NUM_JOINTS + 1));
        data.push_back(static_cast<float>(idx.size()));
 
        double prev_time = 0.0;
        for (size_t k = 0; k < idx.size(); ++k) {
            const auto &pt = traj.points[idx[k]];
            for (size_t j = 0; j < NUM_JOINTS; ++j) {
                data.push_back(static_cast<float>(pt.positions[jmap[j]] * (180.0 / M_PI)));
            }
            double t = rclcpp::Duration(pt.time_from_start).seconds();
            data.push_back(static_cast<float>(k == 0 ? 0.0 : t - prev_time));
            prev_time = t;
        }
 
        auto msg = std_msgs::msg::Float32MultiArray();
        msg.data = std::move(data);
        angles_pub_->publish(msg);
 
        RCLCPP_INFO(this->get_logger(), "Trayectoria enviada: %zu puntos, %.2f s", idx.size(), total_time);
    }
 
    rclcpp::Client<robot_arm_interfaces::srv::PlanPath>::SharedPtr client_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr angles_pub_;
};
 
int main(int argc, char **argv) {
    rclcpp::init(argc, argv);
    auto client_node = std::make_shared<InteractivePlanningClient>();
 
    if (!client_node->wait_for_service(10s)) {
        RCLCPP_ERROR(client_node->get_logger(), "Servicio no disponible");
        rclcpp::shutdown();
        return 1;
    }
 
    std::string input;
    while (rclcpp::ok()) {
        double x, y, z;
        std::cout << "Posición objetivo (x y z) o 'q' para salir: ";
        if (!std::getline(std::cin, input) || input == "q" || input == "Q") break;
 
        std::istringstream iss(input);
        if (!(iss >> x >> y >> z)) {
            RCLCPP_ERROR(client_node->get_logger(), "Entrada inválida. Escriba tres números.");
            continue;
        }
        client_node->send_request(x, y, z);
    }
 
    RCLCPP_INFO(client_node->get_logger(), "Cerrando el cliente.");
    rclcpp::shutdown();
    return 0;
}