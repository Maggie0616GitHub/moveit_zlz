/*********************************************************************
 * 规划管理器的实现
 *********************************************************************/

#include "plan_mgr.h"
#include <rclcpp/logger.hpp>
#include <moveit/robot_state/conversions.h>

namespace siasun_zlz {

const rclcpp::Logger PlanMgr::LOGGER = rclcpp::get_logger("siasun_zlz.plan_mgr");

PlanMgr::PlanMgr(const std::string& yaml_config_file,
                 const std::string& param_namespace,
                 bool allow_internal_ros)
{
  try
  {
    pipeline_wrapper_ = std::make_unique<PlanningPipelineWrapper>(
        yaml_config_file, param_namespace, /*node*/nullptr, allow_internal_ros);
    
    RCLCPP_INFO(LOGGER, "PlanMgr initialized with config file: %s", yaml_config_file.c_str());
    RCLCPP_INFO(LOGGER, "Planner plugin: %s", pipeline_wrapper_->getPlannerPluginName().c_str());
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(LOGGER, "Failed to initialize PlanMgr: %s", e.what());
    throw;
  }
}



bool PlanMgr::planMotion(
    const planning_scene::PlanningSceneConstPtr& planning_scene,
    const std::string& group_name,
    const moveit::core::RobotState& start_state,
    const moveit::core::RobotState& goal_state,
    robot_trajectory::RobotTrajectoryPtr& trajectory)
{
  if (!pipeline_wrapper_ || !pipeline_wrapper_->getPipeline())
  {
    RCLCPP_ERROR(LOGGER, "Pipeline not initialized");
    return false;
  }

  try
  {
    // Create motion plan request
    planning_interface::MotionPlanRequest req;
    req.group_name = group_name;
    req.num_planning_attempts = 5;
    req.allowed_planning_time = 5.0;
    
    // Set start state
    moveit::core::robotStateToRobotStateMsg(start_state, req.start_state);
    
    // Set goal state
    moveit::core::RobotState goal_state_copy(goal_state);
    std::vector<double> joint_values;
    goal_state_copy.copyJointGroupPositions(group_name, joint_values);
    
    moveit_msgs::msg::Constraints goal_constraint;
    for (size_t i = 0; i < joint_values.size(); ++i)
    {
      moveit_msgs::msg::JointConstraint jc;
      jc.joint_name = planning_scene->getRobotModel()
                          ->getJointModelGroup(group_name)
                          ->getJointModelNames()[i];
      jc.position = joint_values[i];
      jc.tolerance_above = 0.01;
      jc.tolerance_below = 0.01;
      jc.weight = 1.0;
      goal_constraint.joint_constraints.push_back(jc);
    }
    req.goal_constraints.push_back(goal_constraint);

    // Plan motion
    planning_interface::MotionPlanResponse res;
    if (!pipeline_wrapper_->generatePlan(planning_scene, req, res))
    {
      RCLCPP_WARN(LOGGER, "Motion planning failed with error code: %d", res.error_code_.val);
      return false;
    }

    // Copy result trajectory
    trajectory = res.trajectory_;
    
    RCLCPP_INFO(LOGGER, "Motion planning succeeded. Trajectory has %ld waypoints",
                trajectory->getWayPointCount());
    
    return true;
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(LOGGER, "Exception during motion planning: %s", e.what());
    return false;
  }
}


}  // namespace siasun_zlz
