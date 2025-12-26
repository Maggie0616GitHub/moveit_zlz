/*********************************************************************
 * PlanningPipeline 包装器 - 使用 YAML 参数节点
 * 
 * 这个包装器将你的自定义参数节点与官方 MoveIt PlanningPipeline 集成
 * 不修改 MoveIt 源码，直接在自己的项目中使用
 *********************************************************************/

#pragma once

#include "planning_pipeline_local.h"
#include <moveit/robot_model_loader/robot_model_loader.h>
#include "siasun_zlz_node.h"
#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <string>

namespace siasun_zlz {

/** \brief Wrapper for MoveIt's PlanningPipeline with YAML parameter support */
class PlanningPipelineWrapper
{
public:
  /** \brief Constructor: load pipeline configuration from YAML file
   *  \param yaml_file_path Path to the YAML configuration file
   *  \param param_namespace Parameter namespace (e.g., "move_group")
   *  \param node Optional ROS node (if nullptr, creates one internally)
   *  \param robot_description_param Name of robot_description parameter
   */
  PlanningPipelineWrapper(
      const std::string& yaml_file_path,
      const std::string& param_namespace = "move_group",
      const std::shared_ptr<rclcpp::Node>& node = nullptr,
      bool allow_internal_ros = false,
      const std::string& robot_description_param = "robot_description");

  /** \brief Get the underlying PlanningPipeline */
  const planning_pipeline::PlanningPipelinePtr& getPipeline() const
  {
    return pipeline_;
  }

  /** \brief Get the ROS node */
  const std::shared_ptr<rclcpp::Node>& getRosNode() const
  {
    return node_;
  }

  /** \brief Get the parameter node */
  const std::shared_ptr<IParameterNode>& getParameterNode() const
  {
    return param_node_;
  }

  /** \brief Get the planner plugin name that was loaded */
  std::string getPlannerPluginName() const
  {
    return pipeline_->getPlannerPluginName();
  }

  /** \brief Get the adapter plugin names that were loaded */
  std::vector<std::string> getAdapterPluginNames() const
  {
    return pipeline_->getAdapterPluginNames();
  }

  /** \brief Access PlannerManager and its planner configurations */
  const planning_interface::PlannerManagerPtr& getPlannerManager() const
  {
    return pipeline_->getPlannerManager();
  }
  planning_interface::PlannerConfigurationMap getPlannerConfigurations() const
  {
    return pipeline_->getPlannerConfigurations();
  }

  /** \brief Call the motion planner
   *  \param planning_scene The planning scene
   *  \param req The motion planning request
   *  \param res The motion planning response (output)
   *  \return True if planning succeeded
   */
  bool generatePlan(
      const planning_scene::PlanningSceneConstPtr& planning_scene,
      const planning_interface::MotionPlanRequest& req,
      planning_interface::MotionPlanResponse& res) const
  {
    return pipeline_->generatePlan(planning_scene, req, res);
  }

  /** \brief Request termination of planning if in progress */
  void terminate() const
  {
    pipeline_->terminate();
  }

private:
  void initialize(
      const std::string& param_namespace,
      const std::string& robot_description_param);

  std::shared_ptr<IParameterNode> param_node_;
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<rclcpp::Context> context_;
  planning_pipeline::PlanningPipelinePtr pipeline_;
};

}  // namespace siasun_zlz
