#include "plan_mgr.h"
#include <moveit/robot_state/robot_state.h>
#include <moveit/robot_state/conversions.h>
#include <moveit/planning_scene/planning_scene.h>
#include <moveit/kinematic_constraints/utils.h>
#include <moveit/rdf_loader/rdf_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_model/joint_model.h>
#include <fstream>
#include <sstream>
#include <iostream>

int main(int argc, char** argv)
{
  try
  {
    std::cout << "=== Siasun Planning Manager Example ===" << std::endl;

    // 从 YAML 配置文件创建规划管理器
    std::cout << "\n--- Creating PlanMgr from YAML config ---" << std::endl;
    
    auto plan_mgr = std::make_unique<siasun_zlz::PlanMgr>(
      "../config/example_params.yaml",
      "bedrobot",
      /*allow_internal_ros=*/true);
    
    std::cout << "Planner: " << plan_mgr->getPlannerName() << std::endl;
    std::cout << "Adapters: ";
    for (const auto& adapter : plan_mgr->getAdapterNames())
      std::cout << adapter << " ";
    std::cout << "\n";

    // 打印 PlannerConfigurationMap 内容，验证配置已经被 OMPL 采纳
    auto cfgs = plan_mgr->getPlannerConfigurations();
    std::cout << "\n--- PlannerConfigurationMap ---" << std::endl;
    for (const auto& kv : cfgs)
    {
      const auto& name = kv.first;
      const auto& s = kv.second;
      std::cout << "Entry: " << name << " (group=" << s.group << ")" << std::endl;
      for (const auto& p : s.config)
      {
        std::cout << "  " << p.first << " = " << p.second << std::endl;
      }
    }

      // ============ 构造规划请求并执行测试 ============
      const std::string GROUP_NAME = "bedrobot_arm";
      const std::string planner_id = "";  // 留空让 OMPL 使用默认配置

      auto readFile = [](const std::string& path) {
        std::ifstream ifs(path);
        std::ostringstream ss;
        ss << ifs.rdbuf();
        return ss.str();
      };

      std::string urdf = readFile("../config/bedrobot.urdf");
      std::string srdf = readFile("../config/bedrobot.srdf");
      if (urdf.empty() || srdf.empty())
        throw std::runtime_error("Failed to read URDF/SRDF");

      rdf_loader::RDFLoader rdf_loader(urdf, srdf);
      moveit::core::RobotModelPtr robot_model = std::make_shared<moveit::core::RobotModel>(
          rdf_loader.getURDF(), rdf_loader.getSRDF());

      // Apply joint limits from YAML so TOTG has acceleration limits
      auto applyJointLimits = [](const std::string& path, const moveit::core::RobotModelPtr& model) {
        try {
          YAML::Node jl = YAML::LoadFile(path);
          if (!jl || !jl["joint_limits"]) return false;
          YAML::Node limits = jl["joint_limits"];
          for (auto it = limits.begin(); it != limits.end(); ++it)
          {
            const std::string joint_name = it->first.as<std::string>();
            if (!model->hasJointModel(joint_name)) continue;
            const YAML::Node& cfg = it->second;
            const moveit::core::JointModel* jm = model->getJointModel(joint_name);
            std::vector<moveit::core::VariableBounds> bounds = jm->getVariableBounds();
            const auto& var_names = jm->getVariableNames();
            const std::size_t n = std::min(bounds.size(), var_names.size());
            for (std::size_t idx = 0; idx < n; ++idx)
            {
              auto& vb = bounds[idx];
              if (cfg["has_velocity_limits"] && cfg["has_velocity_limits"].as<bool>() && cfg["max_velocity"])
              {
                vb.velocity_bounded_ = true;
                vb.max_velocity_ = cfg["max_velocity"].as<double>();
              }
              if (cfg["has_acceleration_limits"] && cfg["has_acceleration_limits"].as<bool>() && cfg["max_acceleration"])
              {
                vb.acceleration_bounded_ = true;
                vb.max_acceleration_ = cfg["max_acceleration"].as<double>();
              }
              if (cfg["has_jerk_limits"] && cfg["has_jerk_limits"].as<bool>() && cfg["max_jerk"])
              {
                vb.jerk_bounded_ = true;
                vb.max_jerk_ = cfg["max_jerk"].as<double>();
              }
            }
            auto* jm_nc = model->getJointModel(joint_name);
            for (std::size_t idx = 0; idx < n; ++idx)
            {
              jm_nc->setVariableBounds(var_names[idx], bounds[idx]);
            }
          }
          return true;
        } catch (...) { return false; }
      };
      applyJointLimits("../config/joint_limits.yaml", robot_model);
      auto planning_scene = std::make_shared<planning_scene::PlanningScene>(robot_model);

      planning_interface::MotionPlanRequest req;
      req.group_name = GROUP_NAME;
      req.planner_id = planner_id;
      req.allowed_planning_time = 2.0;
      req.num_planning_attempts = 5;

      moveit::core::RobotState start_state(robot_model);
      std::vector<double> start_positions = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
      start_state.setJointGroupPositions(GROUP_NAME, start_positions);
      start_state.update();
      moveit::core::robotStateToRobotStateMsg(start_state, req.start_state);

      moveit::core::RobotState goal_state(robot_model);
      std::vector<double> goal_positions = {2.062311, -2.003502, 0.068337, -0.00103, -0.08576, 1.564268};
      goal_state.setJointGroupPositions(GROUP_NAME, goal_positions);
      goal_state.update();
      const moveit::core::JointModelGroup* jmg = robot_model->getJointModelGroup(GROUP_NAME);
      moveit_msgs::msg::Constraints goal_constraints =
          kinematic_constraints::constructGoalConstraints(goal_state, jmg, 0.01);
      req.goal_constraints.push_back(goal_constraints);

      planning_interface::MotionPlanResponse res;
      auto pipeline = plan_mgr->getPipelineWrapper()->getPipeline();
      if (!pipeline->generatePlan(planning_scene, req, res))
      {
        std::cerr << "Planning failed with error code: " << res.error_code_.val << std::endl;
      }
      else
      {
        std::cout << "Planning success. Trajectory waypoints: "
                  << res.trajectory_->getWayPointCount() << std::endl;
      }

  }
  catch (const std::exception& e)
  {
    std::cerr << "Error: " << e.what() << std::endl;
    return 1;
  }

  return 0;
}
