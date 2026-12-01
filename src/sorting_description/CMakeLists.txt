cmake_minimum_required(VERSION 3.8)
project(sorting_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin REQUIRED COMPONENTS register)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)

# Gazebo system plugin: "vacuum" gripper that welds the nearest product to the
# robot tool link with a fixed joint (real physical attachment in Gazebo).
add_library(SortingVacuumGripper SHARED src/VacuumGripper.cc)
target_compile_features(SortingVacuumGripper PUBLIC cxx_std_17)
target_link_libraries(SortingVacuumGripper
  gz-sim::gz-sim
  gz-plugin::register
  gz-transport::gz-transport
  gz-msgs::gz-msgs)

install(TARGETS SortingVacuumGripper LIBRARY DESTINATION lib)
install(DIRECTORY worlds models launch config DESTINATION share/${PROJECT_NAME})

# Export plugin + model paths so Gazebo finds them after `source install/setup.bash`.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/${PROJECT_NAME}.dsv.in")

ament_package()
