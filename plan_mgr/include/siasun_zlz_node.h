/*********************************************************************
 * 自定义参数节点 - 从 YAML 文件读取参数
 *********************************************************************/

#pragma once

#include "parameter_node_interface.h"
#include <yaml-cpp/yaml.h>
#include <map>
#include <fstream>
#include <stdexcept>
namespace rclcpp { class Node; }

namespace siasun_zlz {

class Node : public IParameterNode
{
public:
  /** \brief Load parameters from YAML file */
  explicit Node(const std::string& yaml_file_path)
  {
    loadFromYaml(yaml_file_path);
  }

  /** \brief Initialize from parameter map */
  explicit Node(const std::map<std::string, std::string>& params) 
    : parameters_(params)
  {
  }

  bool has_parameter(const std::string& name) const override
  {
    return parameters_.find(name) != parameters_.end();
  }

  bool get_parameter(const std::string& name, std::string& value) const override
  {
    auto it = parameters_.find(name);
    if (it != parameters_.end())
    {
      value = it->second;
      return true;
    }
    return false;
  }

  const std::map<std::string, std::string>& get_all_parameters() const override
  {
    return parameters_;
  }

  std::shared_ptr<rclcpp::Node> get_ros_node() const override
  {
    return nullptr;
  }

  /** \brief Set parameter programmatically */
  void set_parameter(const std::string& name, const std::string& value)
  {
    parameters_[name] = value;
  }

private:
  std::map<std::string, std::string> parameters_;

  void loadFromYaml(const std::string& yaml_file_path)
  {
    try
    {
      YAML::Node config = YAML::LoadFile(yaml_file_path);
      parseYamlNode(config, "");
    }
    catch (const YAML::Exception& e)
    {
      throw std::runtime_error(
          std::string("Failed to load YAML file: ") + yaml_file_path + 
          "\nError: " + e.what());
    }
    catch (const std::exception& e)
    {
      throw std::runtime_error(
          std::string("Error loading YAML file: ") + yaml_file_path + 
          "\nError: " + e.what());
    }
  }

  void parseYamlNode(const YAML::Node& node, const std::string& prefix)
  {
    if (node.IsMap())
    {
      for (YAML::const_iterator it = node.begin(); it != node.end(); ++it)
      {
        std::string key = it->first.as<std::string>();
        std::string full_key = prefix.empty() ? key : prefix + "." + key;
        
        if (it->second.IsScalar())
        {
          parameters_[full_key] = it->second.as<std::string>();
        }
        else if (it->second.IsMap())
        {
          parseYamlNode(it->second, full_key);
        }
      }
    }
  }
};

}  // namespace siasun_zlz
