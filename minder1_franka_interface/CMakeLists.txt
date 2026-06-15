cmake_minimum_required(VERSION 3.10)
project(minder1_franka_interface)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(urdf REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2 REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(SDL2 REQUIRED)
find_package(yaml-cpp REQUIRED)

find_package(ruckig REQUIRED)

set(SDL2_TTF_LIBRARY "/usr/lib/x86_64-linux-gnu/libSDL2_ttf.so")
set(SDL2_MIXER_LIBRARY "/usr/lib/x86_64-linux-gnu/libSDL2_mixer.so")

find_package(franka_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(minder1_msgs REQUIRED)


find_package(urdfdom REQUIRED)
find_package(urdf REQUIRED)

## 添加 Pinocchio 库的路径
#link_directories(/usr/local/lib)
find_package(pinocchio REQUIRED)
find_package(control_toolbox REQUIRED)

find_package(Qt5 REQUIRED COMPONENTS Widgets)

# This will locate libfranka >= 0.14.0
find_package(Franka 0.14.0 REQUIRED)

find_library(swift_LIBRARIES swift REQUIRED)

find_package(drake HINTS /opt/drake/)
if (${drake_FOUND})
  add_definitions(-DWITH_DRAKE)
  message(STATUS "Found drake lib at ${drake_LIBRARIES}")
else (${drake_FOUND})
  message(WARNING "drake not found")
endif (${drake_FOUND})


qt5_wrap_cpp(MOC_FILES include/qt/ros_qt_window.h)
qt5_wrap_cpp(MOC_FILES include/qt/position_error_window.h)
qt5_wrap_cpp(MOC_FILES include/qt/force_display_window.h)


add_library(
  ${PROJECT_NAME}_LIB
  SHARED
  src/lib/control_options.cpp
  src/lib/control_interfaces.cpp
  src/lib/motion_generator.cpp
  src/lib/franka_gripper_interface.cpp
  src/lib/drake_interface.cpp
  src/lib/msg_aggregator.cpp
  src/lib/msg_converter.cpp
  src/lib/mocap_interface.cpp
  src/lib/sdl2_interface.cpp
  src/lib/sri_interface.cpp
  src/lib/cartesian_motion_planner.cpp
  src/lib/admittance_controller.cpp
  src/lib/energy_tank.cpp

  src/franka_model/franka_bringup.cpp
  src/qt/ros_qt_window.cpp
  src/qt/position_error_window.cpp
  src/qt/force_display_window.cpp
  src/exp_interface/impedance_experiment_base.cpp
  src/exp_interface/biceps_curl_experiment.cpp
  src/exp_interface/experiment_factory.cpp
  src/exp_interface/teleoperation_experiment.cpp
  src/exp_interface/bi_teleoperation_io.cpp
  src/exp_interface/bi_teleoperation_experiment.cpp
  ${MOC_FILES}   # 添加 MOC 生成的文件
)
ament_target_dependencies(
        ${PROJECT_NAME}_LIB
        rclcpp
        rclcpp_action
        std_msgs
        urdf
        tf2
        visualization_msgs
        message_filters
        sensor_msgs
        Franka
        franka_msgs
        std_srvs
        control_msgs
        moveit_msgs
        minder1_msgs
)
target_include_directories(
  ${PROJECT_NAME}_LIB
  PUBLIC
  include
  ${swift_INCLUDE_DIRS}
  ${SDL2_INCLUDE_DIRS}
  ${PINOCCHIO_INLUDE_DIRS}
  ${std_msgs_INCLUDE_DIRS}
)
target_link_libraries(
  ${PROJECT_NAME}_LIB
  ${swift_LIBRARIES}
  ${drake_LIBRARIES}
  ${SDL2_LIBRARIES}
  ${SDL2_TTF_LIBRARY}
  ${SDL2_MIXER_LIBRARY}
  ${urdfdom_LIBRARIES}
  pinocchio::pinocchio
  control_toolbox::control_toolbox
  Qt5::Widgets
  ruckig::ruckig
)

add_executable(ros_qt_node src/qt/ros_qt_node.cpp)
target_include_directories(ros_qt_node PUBLIC include ${std_msgs_INCLUDE_DIRS})
ament_target_dependencies(ros_qt_node rclcpp std_msgs)
target_link_libraries(ros_qt_node
        ${PROJECT_NAME}_LIB   # 改成链接主库
        Qt5::Widgets
)

add_executable(
        key_publisher_node
        src/key_publisher_node.cpp
)
target_include_directories(
        key_publisher_node
        PUBLIC
        include
)
target_link_libraries(
        key_publisher_node
        ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
        key_publisher_node
        rclcpp
)

add_executable(
  minder1_franka_interface
  src/minder1_franka_interface.cpp
)
target_include_directories(
  minder1_franka_interface
  PUBLIC
  include
)
target_link_libraries(
  minder1_franka_interface
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_franka_interface
  rclcpp
)

add_executable(
  minder1_msg_helper
  src/minder1_msg_helper.cpp
)
target_include_directories(
  minder1_msg_helper
  PUBLIC
  include
)
target_link_libraries(
  minder1_msg_helper
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_msg_helper
  rclcpp
)

add_executable(
  minder1_mocap_helper
  src/minder1_mocap_helper.cpp
)
target_include_directories(
  minder1_mocap_helper
  PUBLIC
  include
)
target_link_libraries(
  minder1_mocap_helper
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_mocap_helper
  rclcpp
)

add_executable(
  minder1_gripper_helper
  src/minder1_gripper_helper.cpp
)
target_include_directories(
  minder1_gripper_helper
  PUBLIC
  include
)
target_link_libraries(
  minder1_gripper_helper
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_gripper_helper
  rclcpp
)

add_executable(
  minder1_franka_debug_single_arm
  src/debug/minder1_franka_debug_single_arm.cpp
)
target_include_directories(
  minder1_franka_debug_single_arm
  PUBLIC
  include
)
target_link_libraries(
  minder1_franka_debug_single_arm
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_franka_debug_single_arm
  rclcpp
)

add_executable(
  minder1_franka_debug_jw
  src/debug/minder1_franka_debug_jw.cpp
)
target_include_directories(
  minder1_franka_debug_jw
  PUBLIC
  include
)
target_link_libraries(
  minder1_franka_debug_jw
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_franka_debug_jw
  rclcpp
)

add_executable(
  minder1_franka_debug_relative_transform
  src/debug/minder1_franka_debug_relative_transform.cpp
)
target_include_directories(
  minder1_franka_debug_relative_transform
  PUBLIC
  include
)
target_link_libraries(
  minder1_franka_debug_relative_transform
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_franka_debug_relative_transform
  rclcpp
)

add_executable(
  minder1_franka_debug_sri
  src/debug/minder1_franka_debug_sri.cpp
)
target_include_directories(
  minder1_franka_debug_sri
  PUBLIC
  include
)
target_link_libraries(
  minder1_franka_debug_sri
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_franka_debug_sri
  rclcpp
)

add_executable(
  minder1_franka_debug_check_gravity_compensation
  src/debug/minder1_franka_debug_check_gravity_compensation.cpp
)
target_include_directories(
  minder1_franka_debug_check_gravity_compensation
  PUBLIC
  include
)
target_link_libraries(
  minder1_franka_debug_check_gravity_compensation
  ${PROJECT_NAME}_LIB
  yaml-cpp
)
ament_target_dependencies(
  minder1_franka_debug_check_gravity_compensation
  rclcpp
  yaml-cpp
)

add_executable(
  minder1_franka_debug_gripper
  src/debug/minder1_franka_debug_gripper.cpp
)
target_include_directories(
  minder1_franka_debug_gripper
  PUBLIC
  include
)
target_link_libraries(
  minder1_franka_debug_gripper
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_franka_debug_gripper
  rclcpp
)

add_executable(
  minder1_franka_demo
  src/minder1_franka_demo.cpp
)
target_include_directories(
  minder1_franka_demo
  PUBLIC
  include
)
target_link_libraries(
  minder1_franka_demo
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_franka_demo
  rclcpp
)

add_executable(
  minder1_franka_identification
  src/minder1_franka_identification.cpp
)
target_include_directories(
  minder1_franka_identification
  PUBLIC
  include
)
target_link_libraries(
  minder1_franka_identification
  ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
  minder1_franka_identification
  rclcpp
)

add_executable(
  minder1_ft_sensor_identification
  src/minder1_ft_sensor_identification.cpp
)
target_include_directories(
  minder1_ft_sensor_identification
  PUBLIC
  include
)
target_link_libraries(
  minder1_ft_sensor_identification
  ${PROJECT_NAME}_LIB
  yaml-cpp
)
ament_target_dependencies(
  minder1_ft_sensor_identification
  rclcpp
  yaml-cpp
)

add_executable(
        test_control_error
        src/test_control_error.cpp
)
target_include_directories(
        test_control_error
        PUBLIC
        include
)
target_link_libraries(
        test_control_error
        ${PROJECT_NAME}_LIB
)
ament_target_dependencies(
        test_control_error
        rclcpp
)


install(
  TARGETS
  key_publisher_node
  minder1_franka_interface
  minder1_msg_helper
  minder1_mocap_helper
  minder1_gripper_helper
  minder1_franka_identification
  minder1_ft_sensor_identification
  minder1_franka_debug_single_arm
  minder1_franka_debug_jw
  minder1_franka_debug_sri
  minder1_franka_debug_check_gravity_compensation
  minder1_franka_debug_relative_transform
  minder1_franka_debug_gripper
  minder1_franka_demo
  ros_qt_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  DIRECTORY assets/
  DESTINATION share/${PROJECT_NAME}/assets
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
