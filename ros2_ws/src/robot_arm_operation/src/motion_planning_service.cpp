#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include "robot_arm_interfaces/srv/plan_path.hpp"

// MoveIt
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/planning_interface/planning_interface.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <moveit_visual_tools/moveit_visual_tools.h>
#include <moveit/move_group_interface/move_group_interface.hpp>
#include <moveit/robot_state/conversions.h>
#include <moveit_msgs/msg/position_constraint.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <sensor_msgs/msg/joint_state.hpp>


//GLOBAL VARARIABLES


class PlanningServerNode : public rclcpp::Node{
    public:
        PlanningServerNode (const rclcpp::NodeOptions& options) : Node("planning_server_node", options){
            service_ = this->create_service<robot_arm_interfaces::srv::PlanPath>(
                "PlanPath",
                std::bind(&PlanningServerNode::handle_plan_path_request, this, std::placeholders::_1, std::placeholders::_2));
            RCLCPP_INFO(this->get_logger(), "Planning server node initialized and ready to receive requests.");

            planning_scene_diff_publisher_ = this->create_publisher<moveit_msgs::msg::PlanningScene>("/planning_scene", 10);
        }

        void set_robot_variables(moveit::core::RobotModelPtr robot_model_ptr, const moveit::core::JointModelGroup* joint_model_group_ptr, planning_scene::PlanningScenePtr planning_scene_ptr, planning_interface::PlannerManagerPtr planner_instance_ptr, shape_msgs::msg::SolidPrimitive sphere, std::shared_ptr<moveit::planning_interface::MoveGroupInterface>& move_group, std::shared_ptr<rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>> display_publisher, moveit::core::RobotStatePtr robot_state){
            this->robot_model = robot_model_ptr;
            this->joint_model_group = joint_model_group_ptr;
            this->planning_scene = planning_scene_ptr;
            this->planner_instance = planner_instance_ptr;
            this->sphere = sphere;
            this->move_group = move_group;
            this->display_publisher = display_publisher;
            this->robot_state = robot_state;
        }
    
    private:
        void handle_plan_path_request(const std::shared_ptr<robot_arm_interfaces::srv::PlanPath::Request> request, std::shared_ptr<robot_arm_interfaces::srv::PlanPath::Response> response){
            RCLCPP_INFO(this->get_logger(), "Received planning request");
            std::string planning_group = request->planning_group;

            
            moveit_msgs::msg::Constraints pose_goal;
            pose_goal.name = "pose_goal";

            moveit_msgs::msg::PositionConstraint pcm;
            pcm.header.frame_id = request->target_pose.header.frame_id;
            pcm.link_name = "link_ee";
            pcm.target_point_offset.x = 0.0;
            pcm.target_point_offset.y = 0.0;
            pcm.target_point_offset.z = 0.0;
            
            geometry_msgs::msg::Pose target_pose;
            target_pose.position = request->target_pose.pose.position;
            target_pose.orientation = request->target_pose.pose.orientation;

            pcm.constraint_region.primitives.push_back(sphere);
            pcm.constraint_region.primitive_poses.push_back(target_pose);
            pcm.weight = 1.0;

            pose_goal.position_constraints.push_back(pcm);

            req.group_name = planning_group;
            req.goal_constraints.clear();
            req.goal_constraints.push_back(pose_goal);

            req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y =
                req.workspace_parameters.min_corner.z = -5.0;
            req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y =
                req.workspace_parameters.max_corner.z = 5.0;

            planning_interface::PlanningContextPtr context =
                planner_instance->getPlanningContext(planning_scene, req, res.error_code);
            
            if (!context){
                RCLCPP_ERROR(this->get_logger(), "Failed to create planning context");
                response->success = false;
                response->message = "Failed to create planning context";
                return;
            }
            context->solve(res);
            if (res.error_code.val != res.error_code.SUCCESS){
                RCLCPP_ERROR(this->get_logger(), "Could not compute plan successfully");
                response->success = false;
                response->message = "Could not compute plan successfully";
                return;
            }

            moveit_msgs::msg::DisplayTrajectory display_trajectory;
            moveit_msgs::msg::MotionPlanResponse motion_plan_response;
            res.getMessage(motion_plan_response);

            response->success = true;
            response->message = "Plan computed successfully";
            response->trajectory = motion_plan_response.trajectory;

            display_trajectory.trajectory_start = motion_plan_response.trajectory_start;
            display_trajectory.trajectory.push_back(motion_plan_response.trajectory);
            display_publisher->publish(display_trajectory);

            robot_state->setJointGroupPositions(joint_model_group, motion_plan_response.trajectory.joint_trajectory.points.back().positions);
            planning_scene->setCurrentState(*robot_state.get());

            moveit::planning_interface::MoveGroupInterface::Plan my_plan;
            my_plan.trajectory = motion_plan_response.trajectory;

            // 2. Enviar el plan al controlador de las articulaciones (real o simulado)
            RCLCPP_INFO(this->get_logger(), "Executing plan");
            moveit::core::MoveItErrorCode execute_result = move_group->execute(my_plan);

            if (execute_result.val != moveit::core::MoveItErrorCode::SUCCESS){
                RCLCPP_ERROR(this->get_logger(), "Could not execute plan successfully");
                response->success = false;
                response->message = "Could not execute plan successfully";
                return;
            }

        }

        rclcpp::Service<robot_arm_interfaces::srv::PlanPath>::SharedPtr service_;
        rclcpp::Publisher<moveit_msgs::msg::PlanningScene>::SharedPtr planning_scene_diff_publisher_;
        planning_interface::MotionPlanRequest req;
        planning_interface::MotionPlanResponse res;
        planning_scene::PlanningScenePtr planning_scene;
        planning_interface::PlannerManagerPtr planner_instance;
        moveit::core::RobotModelPtr robot_model;
        const moveit::core::JointModelGroup* joint_model_group;
        moveit::core::RobotStatePtr robot_state;
        shape_msgs::msg::SolidPrimitive sphere;
        std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group;
        std::shared_ptr<rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>> display_publisher;
        
};

int main (int argc, char** argv){
    
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);

    auto node = std::make_shared<PlanningServerNode>(node_options);
    auto LOGGER = node->get_logger();
    
    const std::string PLANNING_GROUP = "arm";
    robot_model_loader::RobotModelLoader robot_model_loader(node->shared_from_this(), "robot_description");
    const moveit::core::RobotModelPtr& robot_model = robot_model_loader.getModel();
    moveit::core::RobotStatePtr robot_state(new moveit::core::RobotState(robot_model));
    const moveit::core::JointModelGroup* joint_model_group = robot_state->getJointModelGroup(PLANNING_GROUP);

    planning_scene::PlanningScenePtr planning_scene(new planning_scene::PlanningScene(robot_model));
    planning_scene->getCurrentStateNonConst().setToDefaultValues(joint_model_group, "ready");

    std::unique_ptr<pluginlib::ClassLoader<planning_interface::PlannerManager>> planner_plugin_loader;
    planning_interface::PlannerManagerPtr planner_instance;
    std::vector<std::string> planner_plugin_names;  

    if (!node->shared_from_this()->get_parameter("ompl.planning_plugins", planner_plugin_names))
        RCLCPP_FATAL(LOGGER, "Could not find planner plugin names");
    try
    {
        planner_plugin_loader.reset(new pluginlib::ClassLoader<planning_interface::PlannerManager>(
            "moveit_core", "planning_interface::PlannerManager"));
    }
    catch (pluginlib::PluginlibException& ex)
    {
        RCLCPP_FATAL(LOGGER, "Exception while creating planning plugin loader %s", ex.what());
    }

    if (planner_plugin_names.empty())
    {
        RCLCPP_ERROR(LOGGER,
                     "No planner plugins defined. Please make sure that the planning_plugins parameter is not empty.");
        return -1;
    }

    const auto& planner_name = planner_plugin_names.at(0);
    try
    {
        planner_instance.reset(planner_plugin_loader->createUnmanagedInstance(planner_name));
        if (!planner_instance->initialize(robot_model, node->shared_from_this(),
                                            node->shared_from_this()->get_namespace()))
            RCLCPP_FATAL(LOGGER, "Could not initialize planner instance");
        RCLCPP_INFO(LOGGER, "Using planning interface '%s'", planner_instance->getDescription().c_str());
    }
    catch (pluginlib::PluginlibException& ex)
    {
        const std::vector<std::string>& classes = planner_plugin_loader->getDeclaredClasses();
        std::stringstream ss;
        for (const auto& cls : classes)
            ss << cls << " ";
        RCLCPP_ERROR(LOGGER, "Exception while loading planner '%s': %s\nAvailable plugins: %s", planner_name.c_str(),
                    ex.what(), ss.str().c_str());
    }

    shape_msgs::msg::SolidPrimitive sphere;
    sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
    sphere.dimensions.push_back(0.01);

    auto move_group = std::make_shared<moveit::planning_interface::MoveGroupInterface>(node->shared_from_this(), PLANNING_GROUP);

    std::shared_ptr<rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>> display_publisher =
        node->create_publisher<moveit_msgs::msg::DisplayTrajectory>("/display_planned_path", 1);

    node->set_robot_variables(robot_model, joint_model_group, planning_scene, planner_instance, sphere, move_group, display_publisher, robot_state);

    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
  
}