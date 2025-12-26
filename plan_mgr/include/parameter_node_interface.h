/*********************************************************************
 * 参数节点接口 - 独立于 MoveIt 和 ROS
 * 放在你自己的项目中，不修改 MoveIt 源码
 *********************************************************************/

#pragma once

#include <string>
#include <memory>
#include <map>

namespace rclcpp { class Node; }

namespace siasun_zlz {

/** \brief Abstract parameter node interface */
class IParameterNode
{
public:
  virtual ~IParameterNode() = default;

  /** \brief Check if a parameter exists */
  virtual bool has_parameter(const std::string& name) const = 0;

  /** \brief Get a parameter value */
  virtual bool get_parameter(const std::string& name, std::string& value) const = 0;

  /** \brief Get all parameters (for debugging) */
  virtual const std::map<std::string, std::string>& get_all_parameters() const = 0;

  /** \brief Get underlying ROS node if available; may be nullptr */
  virtual std::shared_ptr<rclcpp::Node> get_ros_node() const = 0;
};

}  // namespace siasun_zlz
