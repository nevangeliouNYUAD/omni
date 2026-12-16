cmake_minimum_required(VERSION 3.8)
project(omni_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_util REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(yaml-cpp REQUIRED)

set(dependencies
  rclcpp
  nav_msgs
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  nav2_core
  nav2_costmap_2d
  tf2_ros
  tf2
  tf2_geometry_msgs
  tf2_sensor_msgs
  nav2_msgs
  nav2_util
  PCL
  pcl_ros
  pcl_conversions
)

add_executable(goal_points_generator src/goal_points_generator.cpp)
ament_target_dependencies(goal_points_generator ${dependencies})

install(TARGETS goal_points_generator
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(headings_generator src/headings_generator.cpp)
ament_target_dependencies(headings_generator ${dependencies})

install(TARGETS headings_generator
  DESTINATION lib/${PROJECT_NAME}
)

# Add executable for paths_cost_calculator
add_executable(paths_cost_calculator src/paths_cost_finder.cpp)
ament_target_dependencies(paths_cost_calculator ${dependencies})
target_link_libraries(paths_cost_calculator yaml-cpp)

add_executable(NEgoal_points_generator src/NEgoal_points_generator.cpp)
ament_target_dependencies(NEgoal_points_generator ${dependencies})

install(TARGETS NEgoal_points_generator
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(NEheadings_generator src/NEheadings_generator.cpp)
ament_target_dependencies(NEheadings_generator ${dependencies})

install(TARGETS NEheadings_generator
  DESTINATION lib/${PROJECT_NAME}
)

# Add executable for paths_cost_calculator
add_executable(NEpaths_cost_calculator src/NEpaths_cost_finder.cpp)
ament_target_dependencies(NEpaths_cost_calculator ${dependencies})
target_link_libraries(NEpaths_cost_calculator yaml-cpp)


install(TARGETS NEpaths_cost_calculator
  DESTINATION lib/${PROJECT_NAME}
)

#add_executable(explore_unknown_space src/explore_unknown_space.cpp)
#ament_target_dependencies(explore_unknown_space ${dependencies})

#install(TARGETS explore_unknown_space
#  DESTINATION lib/${PROJECT_NAME}
#)

install(DIRECTORY
  launch
  params
  rviz
  config
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
