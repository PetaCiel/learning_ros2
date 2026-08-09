cmake_minimum_required(VERSION 3.8)
project(simple_robot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(simple_robot_action_interfaces REQUIRED)
find_package(simple_robot_msgs REQUIRED)


add_executable(simple_timer_driver src/simple_timer_driver.cpp)
ament_target_dependencies(simple_timer_driver rclcpp geometry_msgs)

add_executable(simple_timer_cmd src/simple_timer_cmd.cpp)
ament_target_dependencies(simple_timer_cmd rclcpp geometry_msgs std_msgs)

add_executable(pid_controll src/pid_controll.cpp src/PIDclass.cpp)
ament_target_dependencies(pid_controll rclcpp geometry_msgs std_msgs nav_msgs tf2)

add_executable(pid_sub_controll src/pid_sub_controll.cpp src/PIDclass.cpp)
ament_target_dependencies(pid_sub_controll rclcpp geometry_msgs std_msgs nav_msgs tf2)

add_executable(bt_executor src/bt_executor.cpp src/PIDclass.cpp)
ament_target_dependencies(bt_executor rclcpp geometry_msgs std_msgs nav_msgs tf2 behaviortree_cpp_v3 ament_index_cpp)

add_executable(bt_executor_omni src/bt_executor_omni.cpp)
ament_target_dependencies(
  bt_executor_omni
  rclcpp
  rclcpp_action
  behaviortree_cpp_v3
  ament_index_cpp
  simple_robot_action_interfaces
  std_msgs
  simple_robot_msgs
)

add_executable(bt_executor_omni_old src/bt_executor_omni_old.cpp src/PIDclass.cpp)
ament_target_dependencies(
  bt_executor_omni_old
  rclcpp
  geometry_msgs
  std_msgs
  nav_msgs
  tf2
  behaviortree_cpp_v3
  ament_index_cpp
)


add_executable(velocity_smoother src/velocity_smoother.cpp)
ament_target_dependencies(velocity_smoother rclcpp geometry_msgs nav_msgs)


add_executable(odom_noise_injector src/odom_noise_injector.cpp)
ament_target_dependencies(
  odom_noise_injector
  rclcpp
  geometry_msgs
  nav_msgs
  tf2_ros
)


add_executable(pid_control_server
  src/pid_control_server.cpp
  src/PIDclass.cpp)
ament_target_dependencies(pid_control_server
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  tf2
  simple_robot_action_interfaces
)

add_executable(ese_action_server
  src/ese_action_server.cpp
  src/PIDclass.cpp
  )
ament_target_dependencies(ese_action_server
  rclcpp
  std_msgs
  simple_robot_msgs
  geometry_msgs
  nav_msgs
  tf2
)


# add_executable(pid_pub_controll src/pid_pub_controll.cpp src/PIDclass.cpp)
# ament_target_dependencies(pid_pub_controll rclcpp geometry_msgs std_msgs nav_msgs tf2)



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

#launchファイルとurdfファイルをインストール
install(
  DIRECTORY urdf launch worlds maps docs rviz
  DESTINATION share/${PROJECT_NAME}
)

#各srcディレクトリの中にあるcppファイルをビルド対象にする
install(TARGETS
  simple_timer_driver
  simple_timer_cmd
  pid_controll
  pid_sub_controll
  bt_executor
  bt_executor_omni
  bt_executor_omni_old
  velocity_smoother
  odom_noise_injector
  pid_control_server
  ese_action_server
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
