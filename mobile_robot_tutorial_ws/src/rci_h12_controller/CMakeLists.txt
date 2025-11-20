cmake_minimum_required(VERSION 3.8)
project(rci_h12_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(pinocchio REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(eiquadprog REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(action_interface REQUIRED)
find_package(unitree_sdk2 REQUIRED)
find_package(unitree_hg REQUIRED)
find_package(h12_bridge REQUIRED)



# Include directories
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${EIGEN3_INCLUDE_DIRS}
  ${PINOCCHIO_INCLUDE_DIRS}
)





add_library(trajectory
  src/trajectory/se3_traj.cpp
  src/trajectory/joint_traj.cpp
)
ament_target_dependencies(trajectory 
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  Eigen3
  pinocchio
)
target_link_libraries(trajectory pinocchio::pinocchio)

add_library(constraint
  src/constraint/constraint_equality.cpp
  src/constraint/constraint_inequality.cpp
  src/constraint/constraint_base.cpp
)

ament_target_dependencies(constraint 
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  Eigen3
  pinocchio
)
target_link_libraries(constraint pinocchio::pinocchio)

add_library(task
  src/task/task_base.cpp
  src/task/task_se3_equality.cpp
  src/task/task_joint_posture_equality.cpp
  src/task/task_joint_velocity_limit_inequality.cpp
  src/task/task_base_fix_equality.cpp
)
ament_target_dependencies(task 
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  Eigen3
  pinocchio
)
target_link_libraries(task constraint pinocchio::pinocchio)

add_library(data
  src/data/hqp_data.cpp
)
ament_target_dependencies(data 
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  Eigen3
  pinocchio
  eiquadprog
)
target_link_libraries(data pinocchio::pinocchio eiquadprog::eiquadprog)



add_library(robot_wrapper src/robot/robot_wrapper.cpp)
ament_target_dependencies(robot_wrapper 
  sensor_msgs
  Eigen3
  pinocchio
)
target_link_libraries(robot_wrapper pinocchio::pinocchio)


add_library(solver src/solver/ik_solver.cpp)
ament_target_dependencies(solver 
  rclcpp 
  sensor_msgs
  std_msgs
  Eigen3
  pinocchio
)
target_link_libraries(solver pinocchio::pinocchio)


add_library(controller src/controller/controller.cpp)
ament_target_dependencies(controller 
  rclcpp 
  sensor_msgs
  std_msgs
  Eigen3
  pinocchio
  geometry_msgs
)
target_link_libraries(controller pinocchio::pinocchio robot_wrapper solver trajectory constraint task data)


add_library(server src/server/server_base.cpp src/server/se3_server.cpp src/server/joint_posture_server.cpp)
ament_target_dependencies(server 
  rclcpp 
  rclcpp_action
  sensor_msgs
  std_msgs
  Eigen3
  pinocchio
  geometry_msgs
  action_interface
)
target_link_libraries(server pinocchio::pinocchio controller robot_wrapper solver)


add_library(robot_action src/real/real.cpp src/simulator/simulator.cpp)
ament_target_dependencies(robot_action 
  rclcpp 
  rclcpp_action
  action_interface
  sensor_msgs
  std_msgs
  Eigen3
  pinocchio
  unitree_hg
  h12_bridge
)
target_link_libraries(robot_action pinocchio::pinocchio unitree_sdk2)




add_executable(main src/main.cpp src/simulator/simulator.cpp src/real/real.cpp)
target_link_libraries(main pinocchio::pinocchio robot_wrapper solver server controller trajectory constraint task data unitree_sdk2)
ament_target_dependencies(main 
  rclcpp 
  rclcpp_action
  action_interface
  sensor_msgs
  Eigen3
  pinocchio
  h12_bridge
  unitree_hg 

)

install(
  TARGETS main
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include/ 
)

install(
  DIRECTORY gui_images/
  DESTINATION include/${PROJECT_NAME}/gui_images/ 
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
