/*********************************************************************
 * 规划管理器 - 你的核心业务类
 * 这个类可以编译成 .so 动态库供外部使用
 *********************************************************************/

#pragma once

#include "planning_pipeline_wrapper.h"
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/planning_interface/planning_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <memory>
#include <string>

namespace siasun_zlz {

class PlanMgr
{
public:
  /** \brief Constructor: initialize with YAML configuration file
   *  \param yaml_config_file Path to YAML configuration file
   *  \param param_namespace Parameter namespace (default: "move_group")
   */
    PlanMgr(const std::string& yaml_config_file,
      const std::string& param_namespace = "move_group",
      bool allow_internal_ros = false);

  virtual ~PlanMgr() = default;

  /** \brief Plan motion from start to goal
   *  \param planning_scene Current planning scene
   *  \param group_name Robot group to plan for
   *  \param start_state Start configuration
   *  \param goal_state Goal configuration
   *  \param trajectory Output trajectory
   *  \return True if planning succeeded
   */
  bool planMotion(
      const planning_scene::PlanningSceneConstPtr& planning_scene,
      const std::string& group_name,
      const moveit::core::RobotState& start_state,
      const moveit::core::RobotState& goal_state,
      robot_trajectory::RobotTrajectoryPtr& trajectory);


  /** \brief Get the planning pipeline */
  const PlanningPipelineWrapper* getPipelineWrapper() const
  {
    return pipeline_wrapper_.get();
  }

  /** \brief Get planner plugin name */
  std::string getPlannerName() const
  {
    return pipeline_wrapper_->getPlannerPluginName();
  }

  /** \brief Get adapter names */
  std::vector<std::string> getAdapterNames() const
  {
    return pipeline_wrapper_->getAdapterPluginNames();
  }

  /** \brief Retrieve the planner configurations from the underlying PlannerManager */
  planning_interface::PlannerConfigurationMap getPlannerConfigurations() const
  {
    return pipeline_wrapper_->getPlannerConfigurations();
  }

  /** \brief Enable/disable path visualization */
  void displayMotionPlans(bool flag)
  {
    pipeline_wrapper_->getPipeline()->displayComputedMotionPlans(flag);
  }

  /** \brief Enable/disable solution path checking */
  void checkSolutionPaths(bool flag)
  {
    pipeline_wrapper_->getPipeline()->checkSolutionPaths(flag);
  }

protected:
  std::unique_ptr<PlanningPipelineWrapper> pipeline_wrapper_;

private:
  static const rclcpp::Logger LOGGER;
};

}  // namespace siasun_zlz
