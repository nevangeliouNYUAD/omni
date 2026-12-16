cmake_minimum_required(VERSION 3.8)
project(omni_motor_ctrl)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(dynamixel_workbench_msgs REQUIRED)
find_package(dynamixel_workbench_toolbox REQUIRED)
find_package(Eigen3 REQUIRED)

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

add_executable(omni_motor_ctrl_velocity src/omni_motor_ctrl_velocity.cpp)
target_include_directories(omni_motor_ctrl_velocity PUBLIC ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(omni_motor_ctrl_velocity ${rclcpp_LIBRARIES})

ament_target_dependencies(omni_motor_ctrl_velocity
  rclcpp
  geometry_msgs
  dynamixel_workbench_msgs
  dynamixel_workbench_toolbox
)

add_executable(omni_motor_bulkctrl_velocity src/omni_motor_bulkctrl_velocity.cpp)
target_include_directories(omni_motor_bulkctrl_velocity PUBLIC ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(omni_motor_bulkctrl_velocity ${rclcpp_LIBRARIES})

ament_target_dependencies(omni_motor_bulkctrl_velocity
  rclcpp
  geometry_msgs
  dynamixel_workbench_msgs
  dynamixel_workbench_toolbox
)

install(TARGETS
omni_motor_bulkctrl_velocity
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(omni_motor_bulkctrl_torque src/omni_motor_bulkctrl_torque.cpp)
target_include_directories(omni_motor_bulkctrl_torque PUBLIC ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(omni_motor_bulkctrl_torque ${rclcpp_LIBRARIES})

ament_target_dependencies(omni_motor_bulkctrl_torque
  rclcpp
  geometry_msgs
  dynamixel_workbench_msgs
  dynamixel_workbench_toolbox
)

install(TARGETS
omni_motor_bulkctrl_torque
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(omni_motor_ctrl_pwm src/omni_motor_ctrl_pwm.cpp)
target_link_libraries(omni_motor_ctrl_pwm ${rclcpp_LIBRARIES})

ament_target_dependencies(omni_motor_ctrl_pwm
  rclcpp
  geometry_msgs
  sensor_msgs
  dynamixel_workbench_msgs
  dynamixel_workbench_toolbox
)

install(TARGETS
omni_motor_ctrl_pwm
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(omni_motor_ctrl_torque2pwm src/omni_motor_ctrl_torque2pwm.cpp)
target_link_libraries(omni_motor_ctrl_torque2pwm ${rclcpp_LIBRARIES})

ament_target_dependencies(omni_motor_ctrl_torque2pwm
  rclcpp
  geometry_msgs
  sensor_msgs
  dynamixel_workbench_msgs
  dynamixel_workbench_toolbox
)

install(TARGETS
omni_motor_ctrl_torque2pwm
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(dxl_characterization src/dxl_characterization.cpp)
target_link_libraries(dxl_characterization ${rclcpp_LIBRARIES})

ament_target_dependencies(dxl_characterization
  rclcpp
  dynamixel_workbench_msgs
  dynamixel_workbench_toolbox
)

install(TARGETS
dxl_characterization
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
