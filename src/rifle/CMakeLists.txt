cmake_minimum_required(VERSION 3.16)
project(rifle)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(CAIRO REQUIRED IMPORTED_TARGET cairo)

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

# LQR 控制器节点
add_executable(controller_node src/controller_node.cpp src/controller_node.h)
target_link_libraries(controller_node Eigen3::Eigen)
ament_target_dependencies(controller_node rclcpp std_msgs sensor_msgs geometry_msgs nav_msgs)

# 启动激活节点（激活控制器并解除 Gazebo 暂停）
add_executable(startup_activator src/startup_activator.cpp)
ament_target_dependencies(startup_activator rclcpp controller_manager_msgs)

# 数据记录与绘图节点
add_executable(plotter_node src/plotter_node.cpp)
target_link_libraries(plotter_node PkgConfig::CAIRO)
ament_target_dependencies(plotter_node rclcpp std_msgs)

# 安装可执行文件
install(TARGETS controller_node startup_activator plotter_node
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

ament_package()
