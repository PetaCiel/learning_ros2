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

add_executable(simple_timer_driver src/simple_timer_driver.cpp)
ament_target_dependencies(simple_timer_driver rclcpp geometry_msgs)
add_executable(simple_timer_cmd src/simple_timer_cmd.cpp)
ament_target_dependencies(simple_timer_cmd rclcpp geometry_msgs std_msgs)


add_executable(pid_controll src/pid_controll.cpp src/PIDclass.cpp)
ament_target_dependencies(pid_controll rclcpp geometry_msgs std_msgs nav_msgs tf2)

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
  DIRECTORY urdf launch
  DESTINATION share/${PROJECT_NAME}
)

#各srcディレクトリの中にあるcppファイルをビルド対象にする
install(TARGETS
  simple_timer_driver
  simple_timer_cmd
  pid_controll
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
