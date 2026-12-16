cmake_minimum_required(VERSION 3.8)
project(omni_pendulum)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(AMT21 REQUIRED amt21_driver)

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

add_executable(omni_pendulum_node src/omni_pendulum_node.cpp)
target_include_directories(omni_pendulum_node PUBLIC ${AMT21_INCLUDE_DIRS})
target_link_libraries(omni_pendulum_node ${rclcpp_LIBRARIES} ${AMT21_LIBRARIES})
target_compile_options(omni_pendulum_node PUBLIC ${AMT21_CFLAGS_OTHER})

ament_target_dependencies(omni_pendulum_node
  rclcpp
  std_msgs
  sensor_msgs
)

add_executable(omni_pendulum_node_mid_calib src/omni_pendulum_node_mid_calib.cpp)
target_include_directories(omni_pendulum_node_mid_calib PUBLIC ${AMT21_INCLUDE_DIRS})
target_link_libraries(omni_pendulum_node_mid_calib ${rclcpp_LIBRARIES} ${AMT21_LIBRARIES})
target_compile_options(omni_pendulum_node_mid_calib PUBLIC ${AMT21_CFLAGS_OTHER})

ament_target_dependencies(omni_pendulum_node_mid_calib
  rclcpp
  std_msgs
  sensor_msgs
)

add_executable(omni_pendulum_stabilize src/omni_pendulum_stabilize.cpp)
target_include_directories(omni_pendulum_stabilize PUBLIC ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(omni_pendulum_stabilize ${rclcpp_LIBRARIES})
target_compile_options(omni_pendulum_stabilize PUBLIC)

ament_target_dependencies(omni_pendulum_stabilize
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_geometry_msgs
)

# --- Testing / Linters ---
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS
omni_pendulum_node
omni_pendulum_stabilize
omni_pendulum_node_mid_calib
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
