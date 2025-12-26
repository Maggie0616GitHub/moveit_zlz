/*********************************************************************
 * Local PlanningPipeline declaration supporting IParameterNode
 *********************************************************************/
#pragma once

#include <memory>
#include <string>
#include <vector>
#include <map>

#include <moveit/planning_interface/planning_interface.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit_msgs/msg/display_trajectory.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <pluginlib/class_loader.hpp>
#include <moveit/planning_request_adapter/planning_request_adapter.h>

#include <rclcpp/rclcpp.hpp>

#include "parameter_node_interface.h"

namespace planning_pipeline {

class PlanningPipeline;
using PlanningPipelinePtr = std::shared_ptr<PlanningPipeline>;

class PlanningPipeline
{
public:
  static const std::string DISPLAY_PATH_TOPIC;
  static const std::string MOTION_PLAN_REQUEST_TOPIC;
  static const std::string MOTION_CONTACTS_TOPIC;

  PlanningPipeline(const moveit::core::RobotModelConstPtr& model,
                   const std::shared_ptr<rclcpp::Node>& node,
                   const std::string& parameter_namespace,
                   const std::string& planner_plugin_param_name,
                   const std::string& adapter_plugins_param_name);

  PlanningPipeline(const moveit::core::RobotModelConstPtr& model,
                   const std::shared_ptr<rclcpp::Node>& node,
                   const std::string& parameter_namespace,
                   const std::string& planner_plugin_name,
                   const std::vector<std::string>& adapter_plugin_names);

  // Parameter-node constructor (no ROS node required)
  PlanningPipeline(const moveit::core::RobotModelConstPtr& model,
                   const std::shared_ptr<siasun_zlz::IParameterNode>& param_node,
                   const std::string& parameter_namespace,
                   const std::string& planner_plugin_param_name,
                   const std::string& adapter_plugins_param_name);

  void configure();

  void displayComputedMotionPlans(bool flag);
  void publishReceivedRequests(bool flag);
  void checkSolutionPaths(bool flag);

  bool generatePlan(const planning_scene::PlanningSceneConstPtr& planning_scene,
                    const planning_interface::MotionPlanRequest& req,
                    planning_interface::MotionPlanResponse& res) const;

  bool generatePlan(const planning_scene::PlanningSceneConstPtr& planning_scene,
                    const planning_interface::MotionPlanRequest& req,
                    planning_interface::MotionPlanResponse& res,
                    std::vector<std::size_t>& adapter_added_state_index) const;

  void terminate() const;

  std::string getPlannerPluginName() const { return planner_plugin_name_; }
  std::vector<std::string> getAdapterPluginNames() const { return adapter_plugin_names_; }

  // Expose PlannerManager and its configuration map
  const planning_interface::PlannerManagerPtr& getPlannerManager() const { return planner_instance_; }
  planning_interface::PlannerConfigurationMap getPlannerConfigurations() const;

private:
  // Minimal state; details implemented in .cpp
  std::shared_ptr<siasun_zlz::IParameterNode> param_node_;
  std::shared_ptr<rclcpp::Node> node_;
  std::string parameter_namespace_;
  std::string planner_plugin_name_;
  std::vector<std::string> adapter_plugin_names_;
  moveit::core::RobotModelConstPtr robot_model_;

  std::unique_ptr<pluginlib::ClassLoader<planning_interface::PlannerManager>> planner_plugin_loader_;
  std::unique_ptr<pluginlib::ClassLoader<planning_request_adapter::PlanningRequestAdapter>> adapter_plugin_loader_;
  std::unique_ptr<planning_request_adapter::PlanningRequestAdapterChain> adapter_chain_;

  rclcpp::Publisher<moveit_msgs::msg::DisplayTrajectory>::SharedPtr display_path_publisher_;
  rclcpp::Publisher<moveit_msgs::msg::MotionPlanRequest>::SharedPtr received_request_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr contacts_publisher_;

  bool display_computed_motion_plans_ {false};
  bool publish_received_requests_ {false};
  bool check_solution_paths_ {false};

  planning_interface::PlannerManagerPtr planner_instance_;
};

} // namespace planning_pipeline

/*********************************************************************
 * RclcppNodeAdapter: implements IParameterNode backed by rclcpp::Node
 *********************************************************************/
namespace siasun_zlz {

class RclcppNodeAdapter : public IParameterNode
{
public:
  explicit RclcppNodeAdapter(const std::shared_ptr<rclcpp::Node>& node) : node_(node) {}

  bool has_parameter(const std::string& name) const override;
  bool get_parameter(const std::string& name, std::string& value) const override;
  const std::map<std::string, std::string>& get_all_parameters() const override { return cache_; }
  std::shared_ptr<rclcpp::Node> get_ros_node() const override { return node_; }

private:
  std::shared_ptr<rclcpp::Node> node_;
  mutable std::map<std::string, std::string> cache_;
};

} // namespace siasun_zlz
