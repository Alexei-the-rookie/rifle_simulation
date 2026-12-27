cmake_minimum_required(VERSION 3.16)
project(rifle)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

set(rifle_MAJOR_VERSION 0)
set(rifle_MINOR_VERSION 0)
set(rifle_PATCH_VERSION 0)
set(rifle_VERSION
  ${rifle_MAJOR_VERSION}.${rifle_MINOR_VERSION}.${rifle_PATCH_VERSION})

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(${EIGEN3_INCLUDE_DIRS})

add_executable(controller_node src/controller_node.cpp src/controller_node.h)
target_link_libraries(controller_node Eigen3::Eigen)
ament_target_dependencies(controller_node rclcpp std_msgs sensor_msgs geometry_msgs)

# 安装可执行文件
install(TARGETS controller_node
        DESTINATION lib/${PROJECT_NAME})

# 安装 URDF 文件
install(DIRECTORY urdf
        DESTINATION share/${PROJECT_NAME})

# 安装 Launch 文件
install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

# 安装 Config 文件
install(DIRECTORY config
        DESTINATION share/${PROJECT_NAME})

# 安装 Plotter 与控制器脚本
install(PROGRAMS
        scripts/plotter_node.py
        scripts/initial_pose_controller.py
        scripts/startup_activator.py
        DESTINATION lib/${PROJECT_NAME})

ament_package()
