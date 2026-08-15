/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2012, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of Willow Garage nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

#include <rclcpp/rclcpp.hpp>
#include <pluginlib/class_loader.hpp>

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

static const rclcpp::Logger LOGGER = rclcpp::get_logger("motion_planning_api_tutorial");


int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::NodeOptions node_options;
    node_options.automatically_declare_parameters_from_overrides(true);
    std::shared_ptr<rclcpp::Node> motion_planning_node =
        rclcpp::Node::make_shared("motion_planning", node_options);

    auto LOGGER = motion_planning_node->get_logger();

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(motion_planning_node);
    std::thread([&executor]() { executor.spin(); }).detach();

    const std::string PLANNING_GROUP = "arm";
    robot_model_loader::RobotModelLoader robot_model_loader(motion_planning_node, "robot_description");
    const moveit::core::RobotModelPtr& robot_model = robot_model_loader.getModel();
    moveit::core::RobotStatePtr robot_state(new moveit::core::RobotState(robot_model));
    const moveit::core::JointModelGroup* joint_model_group = robot_state->getJointModelGroup(PLANNING_GROUP);

    planning_scene::PlanningScenePtr planning_scene(new planning_scene::PlanningScene(robot_model));
    planning_scene->getCurrentStateNonConst().setToDefaultValues(joint_model_group, "ready");

    std::unique_ptr<pluginlib::ClassLoader<planning_interface::PlannerManager>> planner_plugin_loader;
    planning_interface::PlannerManagerPtr planner_instance;
    std::vector<std::string> planner_plugin_names;  

    if (!motion_planning_node->get_parameter("ompl.planning_plugins", planner_plugin_names))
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
        if (!planner_instance->initialize(robot_model, motion_planning_node,
                                            motion_planning_node->get_namespace()))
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

    moveit::planning_interface::MoveGroupInterface move_group(motion_planning_node, PLANNING_GROUP);

    namespace rvt = rviz_visual_tools;
    moveit_visual_tools::MoveItVisualTools visual_tools(motion_planning_node, "base_link",
                                                        "motion_planning", move_group.getRobotModel());
    visual_tools.enableBatchPublishing();
    visual_tools.deleteAllMarkers();  
    visual_tools.trigger();
    
    visual_tools.loadRemoteControl();
   
    Eigen::Isometry3d text_pose = Eigen::Isometry3d::Identity();
    text_pose.translation().z() = 1.75;
    visual_tools.publishText(text_pose, "Motion Planning API Demo", rvt::WHITE, rvt::XLARGE);
    visual_tools.trigger();

    visual_tools.prompt("Press 'next' in the RvizVisualToolsGui window to start the demo");
    visual_tools.trigger();

    planning_interface::MotionPlanRequest req;
    planning_interface::MotionPlanResponse res;

    // Region de tolerancia comun para las restricciones de posicion (Esfera de 1 cm)
    shape_msgs::msg::SolidPrimitive sphere;
    sphere.type = shape_msgs::msg::SolidPrimitive::SPHERE;
    sphere.dimensions.push_back(0.01); // 0.01 m = 1 cm

    // ==========================================
    // META 1: Posicion Cartesiana (PositionConstraint)
    // ==========================================
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "base_link";
    pose.pose.position.x = -0.318106;
    pose.pose.position.y = -0.217754;
    pose.pose.position.z = 0.0827757;

    moveit_msgs::msg::Constraints pose_goal;
    pose_goal.name = "position_only_goal_1";

    moveit_msgs::msg::PositionConstraint pcm1;
    pcm1.header.frame_id = "base_link";
    pcm1.link_name = "link_ee";
    pcm1.target_point_offset.x = 0.0;
    pcm1.target_point_offset.y = 0.0;
    pcm1.target_point_offset.z = 0.0;

    geometry_msgs::msg::Pose target_pose_1;
    target_pose_1.position = pose.pose.position;
    target_pose_1.orientation.w = 1.0;

    pcm1.constraint_region.primitives.push_back(sphere);
    pcm1.constraint_region.primitive_poses.push_back(target_pose_1);
    pcm1.weight = 1.0;

    pose_goal.position_constraints.push_back(pcm1);

    req.group_name = PLANNING_GROUP;
    req.goal_constraints.clear();
    req.goal_constraints.push_back(pose_goal);

    req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y =
        req.workspace_parameters.min_corner.z = -5.0;
    req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y =
        req.workspace_parameters.max_corner.z = 5.0;

    planning_interface::PlanningContextPtr context =
        planner_instance->getPlanningContext(planning_scene, req, res.error_code);

    if (!context)
    {
        RCLCPP_ERROR(LOGGER, "Failed to create planning context");
        return -1;
    }

    context->solve(res);
    if (res.error_code.val != res.error_code.SUCCESS)
    {
        RCLCPP_ERROR(LOGGER, "Could not compute plan successfully for Meta 1");
        return -1;
    }

    std::shared_ptr<rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>> display_publisher =
        motion_planning_node->create_publisher<moveit_msgs::msg::DisplayTrajectory>("/display_planned_path", 1);
    moveit_msgs::msg::DisplayTrajectory display_trajectory;

    moveit_msgs::msg::MotionPlanResponse response;
    res.getMessage(response);

    display_trajectory.trajectory_start = response.trajectory_start;
    display_trajectory.trajectory.push_back(response.trajectory);
    visual_tools.publishTrajectoryLine(display_trajectory.trajectory.back(), joint_model_group);
    visual_tools.trigger();
    display_publisher->publish(display_trajectory);

    // Actualizar el estado en el planning scene al final de la trayectoria
    robot_state->setJointGroupPositions(joint_model_group, response.trajectory.joint_trajectory.points.back().positions);
    planning_scene->setCurrentState(*robot_state.get());

    visual_tools.publishAxisLabeled(pose.pose, "goal_1");
    visual_tools.publishText(text_pose, "Pose Goal (1)", rvt::WHITE, rvt::XLARGE);
    visual_tools.trigger();

    visual_tools.prompt("Press 'next' in the RvizVisualToolsGui window to continue the demo");

    // ==========================================
    // META 2: Espacio Articular (Joint Goal)
    // ==========================================
    moveit::core::RobotState goal_state_2(robot_model);
    std::vector<double> joint_values_2 = { 0.0, -0.5, 0.5, 0.0, 0.0 };
    goal_state_2.setJointGroupPositions(joint_model_group, joint_values_2);
    moveit_msgs::msg::Constraints joint_goal =
        kinematic_constraints::constructGoalConstraints(goal_state_2, joint_model_group);

    req.goal_constraints.clear();
    req.goal_constraints.push_back(joint_goal);

    context = planner_instance->getPlanningContext(planning_scene, req, res.error_code);
    context->solve(res);

    if (res.error_code.val != res.error_code.SUCCESS)
    {
        RCLCPP_ERROR(LOGGER, "Could not compute plan successfully for Meta 2");
        return -1;
    }

    res.getMessage(response);
    display_trajectory.trajectory.push_back(response.trajectory);

    visual_tools.publishTrajectoryLine(display_trajectory.trajectory.back(), joint_model_group);
    visual_tools.trigger();
    display_publisher->publish(display_trajectory);

    robot_state->setJointGroupPositions(joint_model_group, response.trajectory.joint_trajectory.points.back().positions);
    planning_scene->setCurrentState(*robot_state.get());

    visual_tools.publishAxisLabeled(pose.pose, "goal_2");
    visual_tools.publishText(text_pose, "Joint Space Goal (2)", rvt::WHITE, rvt::XLARGE);
    visual_tools.trigger();

    visual_tools.prompt("Press 'next' in the RvizVisualToolsGui window to continue the demo");

    // ==========================================
    // META 3: Regreso a Meta 1 (Reusando PositionConstraint de Meta 1)
    // ==========================================
    req.goal_constraints.clear();
    req.goal_constraints.push_back(pose_goal);

    context = planner_instance->getPlanningContext(planning_scene, req, res.error_code);
    context->solve(res);
    res.getMessage(response);

    display_trajectory.trajectory.push_back(response.trajectory);
    visual_tools.publishTrajectoryLine(display_trajectory.trajectory.back(), joint_model_group);
    visual_tools.trigger();
    display_publisher->publish(display_trajectory);

    robot_state->setJointGroupPositions(joint_model_group, response.trajectory.joint_trajectory.points.back().positions);
    planning_scene->setCurrentState(*robot_state.get());

    visual_tools.trigger();

    visual_tools.prompt("Press 'next' in the RvizVisualToolsGui window to continue the demo");

    // ==========================================
    // META 4: Segunda Posicion Cartesiana (PositionConstraint)
    // ==========================================
    pose.pose.position.x = 0.121;
    pose.pose.position.y = -0.385;
    pose.pose.position.z = 0.531;

    moveit_msgs::msg::Constraints pose_goal_2;
    pose_goal_2.name = "position_only_goal_4";

    moveit_msgs::msg::PositionConstraint pcm4;
    pcm4.header.frame_id = "base_link";
    pcm4.link_name = "link_ee";
    pcm4.target_point_offset.x = 0.0;
    pcm4.target_point_offset.y = 0.0;
    pcm4.target_point_offset.z = 0.0;

    geometry_msgs::msg::Pose target_pose_4;
    target_pose_4.position = pose.pose.position;
    target_pose_4.orientation.w = 1.0;

    pcm4.constraint_region.primitives.push_back(sphere);
    pcm4.constraint_region.primitive_poses.push_back(target_pose_4);
    pcm4.weight = 1.0;

    pose_goal_2.position_constraints.push_back(pcm4);

    req.goal_constraints.clear();
    req.goal_constraints.push_back(pose_goal_2);

    req.workspace_parameters.min_corner.x = req.workspace_parameters.min_corner.y =
        req.workspace_parameters.min_corner.z = -2.0;
    req.workspace_parameters.max_corner.x = req.workspace_parameters.max_corner.y =
        req.workspace_parameters.max_corner.z = 2.0;

    context = planner_instance->getPlanningContext(planning_scene, req, res.error_code);
    context->solve(res);
    res.getMessage(response);

    display_trajectory.trajectory.push_back(response.trajectory);
    visual_tools.publishTrajectoryLine(display_trajectory.trajectory.back(), joint_model_group);
    visual_tools.trigger();
    display_publisher->publish(display_trajectory);

    robot_state->setJointGroupPositions(joint_model_group, response.trajectory.joint_trajectory.points.back().positions);
    planning_scene->setCurrentState(*robot_state.get());

    visual_tools.publishAxisLabeled(pose.pose, "goal_3");
    visual_tools.publishText(text_pose, "Motion Plan (4)", rvt::WHITE, rvt::XLARGE);
    visual_tools.trigger();

    rclcpp::shutdown();
    return 0;
}