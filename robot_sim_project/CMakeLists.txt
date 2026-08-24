cmake_minimum_required(VERSION 3.20)
project(robot_sim_project)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_executable(cmd_vel_publisher src/cmd_vel_publisher.cpp)
target_link_libraries(cmd_vel_publisher PRIVATE rclcpp::rclcpp ${geometry_msgs_TARGETS})

add_executable(joint_demo_publisher src/joint_demo_publisher.cpp)
target_link_libraries(joint_demo_publisher PRIVATE rclcpp::rclcpp ${sensor_msgs_TARGETS})

add_executable(gazebo_arm_demo src/gazebo_arm_demo.cpp)
target_link_libraries(gazebo_arm_demo PRIVATE rclcpp::rclcpp ${std_msgs_TARGETS})

add_executable(arm_task_controller src/arm_task_controller.cpp)
target_link_libraries(arm_task_controller PRIVATE rclcpp::rclcpp ${std_msgs_TARGETS} ${std_srvs_TARGETS})

add_executable(arm_observation_publisher src/arm_observation_publisher.cpp)
target_link_libraries(arm_observation_publisher PRIVATE rclcpp::rclcpp ${sensor_msgs_TARGETS} ${std_msgs_TARGETS})

add_executable(arm_task_evaluator src/arm_task_evaluator.cpp)
target_link_libraries(arm_task_evaluator PRIVATE rclcpp::rclcpp ${std_msgs_TARGETS} ${std_srvs_TARGETS})

install(TARGETS
  cmd_vel_publisher
  joint_demo_publisher
  gazebo_arm_demo
  arm_task_controller
  arm_observation_publisher
  arm_task_evaluator
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/base_yaw_model_controller.py
  scripts/color_block_detector.py
  scripts/color_sorting_scene_reset_service.py
  scripts/contact_monitor.py
  scripts/cube_reset_service.py
  scripts/grasp_constraint_node.py
  scripts/gazebo_named_pose_publisher.py
  scripts/sorting_task_manager.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  urdf
  rviz
  config
  worlds
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
