cmake_minimum_required(VERSION 3.16)
project(rifle)

set(rifle_MAJOR_VERSION 0)
set(rifle_MINOR_VERSION 0)
set(rifle_PATCH_VERSION 0)
set(rifle_VERSION
  ${rifle_MAJOR_VERSION}.${rifle_MINOR_VERSION}.${rifle_PATCH_VERSION})

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# find dependencies
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
