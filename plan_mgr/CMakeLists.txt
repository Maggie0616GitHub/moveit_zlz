cmake_minimum_required(VERSION 3.10)
project(siasun_zlz_planning)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 查找依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_planners_ompl REQUIRED)
find_package(yaml-cpp REQUIRED)


# 包含目录
include_directories(
  include
)

# 创建库
add_library(plan_mgr SHARED
  src/planning_pipeline_wrapper.cpp
  src/plan_mgr.cpp
  src/planning_pipeline.cpp
)

ament_target_dependencies(plan_mgr
  rclcpp
  moveit_core
  moveit_ros_planning
  moveit_ros_planning_interface
  moveit_planners_ompl
)

# 链接非ament依赖库
target_link_libraries(plan_mgr
  yaml-cpp
)

# 安装库
install(
  TARGETS plan_mgr
  LIBRARY DESTINATION lib
)

# 安装头文件
install(
  DIRECTORY include/
  DESTINATION include
)

# 安装配置文件
install(
  DIRECTORY config/
  DESTINATION share/siasun_zlz_planning/config
)

add_executable(planning_example
  examples/planning_example.cpp
)

target_link_libraries(planning_example
  plan_mgr
)

# 安装示例
install(
  TARGETS planning_example
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

# 导出包
ament_package()
