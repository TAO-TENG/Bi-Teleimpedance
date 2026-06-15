cmake_minimum_required(VERSION 3.8)
project(minder1_msgs)

if (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif ()

find_package(ament_cmake REQUIRED)
# Find rosidl_default_generators is necessary for generating python files
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
        "action/ExecuteCartesianPose.action"
        "action/ExecuteJointPositions.action"
        "action/ExecuteJointWaypoints.action"
        "srv/SetIntuitiveJointStiffness.srv"
        "srv/SetJointDiscountFactors.srv"
        "srv/SetIntuitiveJointDiscountFactors.srv"
        "msg/MissionState.msg"
        "msg/ControlError.msg"
        "msg/EnergyEstimator.msg"
        DEPENDENCIES std_msgs geometry_msgs sensor_msgs trajectory_msgs builtin_interfaces
)

if (BUILD_TESTING)
    find_package(ament_lint_auto REQUIRED)
    # the following line skips the linter which checks for copyrights
    # comment the line when a copyright and license is added to all source files
    set(ament_cmake_copyright_FOUND TRUE)
    # the following line skips cpplint (only works in a git repo)
    # comment the line when this package is in a git repo and when
    # a copyright and license is added to all source files
    set(ament_cmake_cpplint_FOUND TRUE)
    ament_lint_auto_find_test_dependencies()
endif ()

ament_package()
