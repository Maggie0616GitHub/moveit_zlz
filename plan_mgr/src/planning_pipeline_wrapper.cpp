/*********************************************************************
 * PlanningPipeline 包装器的实现
 *********************************************************************/

#include "planning_pipeline_wrapper.h"
#include <rclcpp/logger.hpp>
#include <moveit/rdf_loader/rdf_loader.h>
#include <moveit/robot_model/robot_model.h>
#include <moveit/robot_model/joint_model.h>
#include <fstream>
#include <sstream>
#include <yaml-cpp/yaml.h>

namespace siasun_zlz {

static const rclcpp::Logger LOGGER = rclcpp::get_logger("siasun_zlz.planning_pipeline");

namespace {
std::string readFileToString(const std::string& path)
{
  std::ifstream ifs(path);
  if (!ifs)
    return {};
  std::ostringstream ss;
  ss << ifs.rdbuf();
  return ss.str();
}

void declareYamlAsParameters(const YAML::Node& node,
                             const std::shared_ptr<rclcpp::Node>& ros_node,
                             const std::string& ns_prefix,
                             const std::string& local_prefix)
{
  if (!ros_node) return;
  if (!node || (!node.IsMap() && !node.IsSequence() && !node.IsScalar())) return;

  auto make_full_name = [&](const std::string& key) {
    if (local_prefix.empty()) return ns_prefix + "." + key;
    return ns_prefix + "." + local_prefix + "." + key;
  };

  if (node.IsMap())
  {
    for (auto it = node.begin(); it != node.end(); ++it)
    {
      const std::string key = it->first.as<std::string>();
      const YAML::Node& val = it->second;
      if (val.IsMap())
      {
        const std::string next_local = local_prefix.empty() ? key : local_prefix + "." + key;
        declareYamlAsParameters(val, ros_node, ns_prefix, next_local);
      }
      else if (val.IsSequence())
      {
        std::vector<std::string> vec;
        vec.reserve(val.size());
        for (std::size_t i = 0; i < val.size(); ++i)
        {
          if (val[i].IsScalar())
            vec.push_back(val[i].as<std::string>());
        }
        const std::string full = make_full_name(key);
        if (!ros_node->has_parameter(full))
          ros_node->declare_parameter(full, vec);
        else
          ros_node->set_parameter(rclcpp::Parameter(full, vec));
      }
      else if (val.IsScalar())
      {
        const std::string full = make_full_name(key);
        // Try bool -> int -> double -> string, in that order
        try {
          bool b = val.as<bool>();
          if (!ros_node->has_parameter(full)) ros_node->declare_parameter(full, b);
          else ros_node->set_parameter(rclcpp::Parameter(full, b));
          continue;
        } catch (...) {}
        try {
          int64_t i = val.as<int64_t>();
          if (!ros_node->has_parameter(full)) ros_node->declare_parameter(full, i);
          else ros_node->set_parameter(rclcpp::Parameter(full, i));
          continue;
        } catch (...) {}
        try {
          double d = val.as<double>();
          if (!ros_node->has_parameter(full)) ros_node->declare_parameter(full, d);
          else ros_node->set_parameter(rclcpp::Parameter(full, d));
          continue;
        } catch (...) {}
        {
          std::string s = val.as<std::string>();
          if (!ros_node->has_parameter(full)) ros_node->declare_parameter(full, s);
          else ros_node->set_parameter(rclcpp::Parameter(full, s));
        }
      }
    }
  }
}

bool applyJointLimitsFromYaml(const std::string& path, const moveit::core::RobotModelPtr& model)
{
  if (!model) return false;
  YAML::Node jl = YAML::LoadFile(path);
  if (!jl || !jl["joint_limits"]) return false;
  YAML::Node limits = jl["joint_limits"];
  for (auto it = limits.begin(); it != limits.end(); ++it)
  {
    const std::string joint_name = it->first.as<std::string>();
    const YAML::Node& cfg = it->second;
    if (!model->hasJointModel(joint_name))
      continue;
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
}
}

PlanningPipelineWrapper::PlanningPipelineWrapper(
    const std::string& yaml_file_path,
    const std::string& param_namespace,
  const std::shared_ptr<rclcpp::Node>& node,
  bool allow_internal_ros,
    const std::string& robot_description_param)
{
  // Create parameter node from YAML file
  param_node_ = std::make_shared<siasun_zlz::Node>(yaml_file_path);

  std::cout << "YAML configuration loaded from: " << yaml_file_path << std::endl;
  
  // Print all parameters from param_node_
  const auto& all_params = param_node_->get_all_parameters();
  std::cout << "\n=== All Parameters in param_node_ (total: " << all_params.size() << ") ===" << std::endl;
  for (const auto& param : all_params)
  {
    std::cout << "  " << param.first << " = " << param.second << std::endl;
  }
  std::cout << "=== End of Parameters ===" << std::endl;
  
  // Use provided ROS node if any; optionally create an internal minimal ROS node if allowed
  node_ = node;
  if (!node_ && allow_internal_ros)
  {
    rclcpp::InitOptions init_options;
    init_options.auto_initialize_logging(false);
    context_ = std::make_shared<rclcpp::Context>();
    context_->init(0, nullptr, init_options);

    rclcpp::NodeOptions node_options;
    node_options.context(context_);
    node_options.use_global_arguments(false);
    node_options.allow_undeclared_parameters(true);
    node_options.automatically_declare_parameters_from_overrides(true);
    // Minimize DDS endpoints: disable parameter services/event publisher and rosout
    node_options.start_parameter_services(false);
    node_options.start_parameter_event_publisher(false);
    node_options.enable_rosout(false);
    node_ = std::make_shared<rclcpp::Node>("planning_pipeline_internal", node_options);
  }
  

  // Optionally load joint limits YAML if path provided under robot_model.joint_limits_path
  std::string jl_path;
  const std::string jl_key = param_namespace + ".robot_model.joint_limits_path";
  if (param_node_->get_parameter(jl_key, jl_path) && !jl_path.empty())
  {
    try
    {
      YAML::Node jl = YAML::LoadFile(jl_path);
      declareYamlAsParameters(jl, node_, "robot_description_planning", "");
      RCLCPP_INFO(LOGGER, "Joint limits loaded into parameters from: %s", jl_path.c_str());
    }
    catch (const std::exception& e)
    {
      RCLCPP_WARN(LOGGER, "Failed to load joint limits YAML '%s': %s", jl_path.c_str(), e.what());
    }
  }

  initialize(param_namespace, robot_description_param);


}

void PlanningPipelineWrapper::initialize(
    const std::string& param_namespace,
    const std::string& robot_description_param)
{
  try
  {
    // Load RobotModel from URDF/SRDF files via YAML config to avoid DDS.
    // Try namespaced keys first, then global keys.

    std::string urdf_path;
    std::string srdf_path;
    const std::string urdf_key_ns = param_namespace + ".robot_model.urdf_path";
    const std::string srdf_key_ns = param_namespace + ".robot_model.srdf_path";

    if (!param_node_->get_parameter(urdf_key_ns, urdf_path))
      param_node_->get_parameter("robot_model.urdf_path", urdf_path);
    if (!param_node_->get_parameter(srdf_key_ns, srdf_path))
      param_node_->get_parameter("robot_model.srdf_path", srdf_path);

    if (urdf_path.empty() || srdf_path.empty())
    {
      throw std::runtime_error(
          "URDF/SRDF paths not provided. Please set '" + urdf_key_ns + "' and '" + srdf_key_ns +
          "' (or global 'robot_model.urdf_path'/'robot_model.srdf_path') in the YAML config.");
    }

    std::string urdf_string = readFileToString(urdf_path);
    std::string srdf_string = readFileToString(srdf_path);
    if (urdf_string.empty() || srdf_string.empty())
    {
      throw std::runtime_error("Failed to read URDF/SRDF files: '" + urdf_path + "' and '" + srdf_path + "'.");
    }

    rdf_loader::RDFLoader rdf_loader(urdf_string, srdf_string);
    auto urdf_model = rdf_loader.getURDF();
    auto srdf_model = rdf_loader.getSRDF() ? rdf_loader.getSRDF() : std::make_shared<srdf::Model>();

    moveit::core::RobotModelPtr robot_model = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
    if (!robot_model)
    {
      throw std::runtime_error("Unable to construct RobotModel from URDF/SRDF.");
    }
    RCLCPP_INFO(LOGGER, "RobotModel loaded successfully from files: %s, %s",
                urdf_path.c_str(), srdf_path.c_str());

    // Apply joint limits overrides if provided
    std::string jl_path;
    const std::string jl_key = param_namespace + ".robot_model.joint_limits_path";
    if (param_node_->get_parameter(jl_key, jl_path) && !jl_path.empty())
    {
      if (applyJointLimitsFromYaml(jl_path, robot_model))
        RCLCPP_INFO(LOGGER, "Joint limits applied to RobotModel from: %s", jl_path.c_str());
      else
        RCLCPP_WARN(LOGGER, "Failed to apply joint limits from: %s", jl_path.c_str());
    }

    // Read planner plugin name from YAML
    std::string planner_plugin_fullname = param_namespace + ".planning_plugin";
    std::string planner_plugin_name;
    
    if (!param_node_->get_parameter(planner_plugin_fullname, planner_plugin_name))
    {
      // Try without namespace
      if (!param_node_->get_parameter("planning_plugin", planner_plugin_name))
      {
        throw std::runtime_error(
            "Could not find 'planning_plugin' parameter in configuration. "
            "Expected: '" + planner_plugin_fullname + "' or 'planning_plugin'");
      }
    }

    RCLCPP_INFO(LOGGER, "Loading planning plugin: %s", planner_plugin_name.c_str());

    // Read adapter plugins from YAML
    std::string adapters_fullname = param_namespace + ".request_adapters";
    std::string adapters_str;
    std::vector<std::string> adapter_names;
    
    if (param_node_->get_parameter(adapters_fullname, adapters_str))
    {
      // Parse space-separated adapter names
      std::istringstream iss(adapters_str);
      std::string adapter;
      while (iss >> adapter)
      {
        adapter_names.push_back(adapter);
      }
    }
    else
    {
      // Try without namespace
      if (param_node_->get_parameter("request_adapters", adapters_str))
      {
        std::istringstream iss(adapters_str);
        std::string adapter;
        while (iss >> adapter)
        {
          adapter_names.push_back(adapter);
        }
      }
    }

    // Prefer node-based constructor when a ROS node is available (provided or internal).
    if (node_)
    {
      if (adapter_names.empty())
      {
        pipeline_ = std::make_shared<planning_pipeline::PlanningPipeline>(
            robot_model, node_, param_namespace, planner_plugin_name, std::vector<std::string>());
      }
      else
      {
        pipeline_ = std::make_shared<planning_pipeline::PlanningPipeline>(
            robot_model, node_, param_namespace, planner_plugin_name, adapter_names);
      }
    }
    else
    {
      // Fallback to parameter-node constructor to avoid DDS requirement
      pipeline_ = std::make_shared<planning_pipeline::PlanningPipeline>(
          robot_model, param_node_, param_namespace,
          "planning_plugin",
          "request_adapters");
    }

    // 1. 定义规划组和配置名称
    std::string group_name = "bedrobot_arm";
    // 建议采用 "组名[配置名]" 的格式，这是 MoveIt 的习惯写法
    std::string config_name = group_name + "[RRTConnectkConfigDefault]";

    // 2. 创建具体算法的配置
    planning_interface::PlannerConfigurationSettings common_config;
    common_config.name = config_name;
    common_config.group = group_name;

    // 填充参数 (对应 YAML 中的 planner_configs 部分)
    // 注意：所有值都必须是 std::string
    common_config.config["type"] = "geometric::RRTConnect";
    common_config.config["range"] = "0.1";
    common_config.config["longest_valid_segment_fraction"] = "0.05";
    common_config.config["maximum_waypoint_distance"] = "2";

    // 3. 填充组级参数 (对应 YAML 中 bedrobot_arm: 下的直接参数)
    // 这些参数通常由 OMPL 插件在搜索配置图时读取
    common_config.config["enforce_constrained_state_space"] = "true";
    common_config.config["projection_evaluator"] = "joints(joint1,joint2)";

    // 4. 封装进 Map 并注入 Pipeline
    std::map<std::string, planning_interface::PlannerConfigurationSettings> planner_configs;
    planner_configs[common_config.name] = common_config;
    // 也可以额外添加一个不带组名的 key 作为缺省
    planner_configs["RRTConnectkConfigDefault"] = common_config;

    pipeline_->getPlannerManager()->setPlannerConfigurations(planner_configs);


    RCLCPP_INFO(LOGGER, "Planning pipeline initialized successfully");
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(LOGGER, "Failed to initialize planning pipeline: %s", e.what());
    throw;
  }
}

}  // namespace siasun_zlz
