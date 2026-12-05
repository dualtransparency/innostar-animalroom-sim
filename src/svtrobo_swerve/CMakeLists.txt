cmake_minimum_required(VERSION 3.8)
project(svtrobo_swerve)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)

include_directories(include)

add_library(svtrobo_swerve_motors
  src/steering_motor.cpp
  src/wheel_motor.cpp
)
ament_target_dependencies(svtrobo_swerve_motors rclcpp std_msgs)

add_executable(svtrobo_swerve_node
  src/main.cpp
  src/swerve_node.cpp
)
target_link_libraries(svtrobo_swerve_node svtrobo_swerve_motors)
ament_target_dependencies(svtrobo_swerve_node
  rclcpp
  std_msgs
  geometry_msgs
)

add_executable(steering_zero_calibrator
  src/steering_zero_calibrator.cpp
)
target_link_libraries(steering_zero_calibrator svtrobo_swerve_motors)
ament_target_dependencies(steering_zero_calibrator
  ament_index_cpp
)

# AiMotor 升降杆（Modbus RS485 /dev/ttyACM0）
add_executable(lift_state_node
  src/aimotor_position_node.cpp
)
ament_target_dependencies(lift_state_node rclcpp std_msgs)

# 霍尔竹节升降（可选，不进 bringup；默认 /dev/ttyUSB0）
add_executable(hall_rs485_controller_node
  src/hall_rs485_node.cpp
)
ament_target_dependencies(hall_rs485_controller_node rclcpp std_msgs)

# 轮毂反馈：转速 / 位置 / 状态（can3）
add_executable(zlac8015d_rpm_node
  src/zlac8015d_rpm_node.cpp
)
ament_target_dependencies(zlac8015d_rpm_node rclcpp std_msgs)

# 升降/转向/轮毂健康汇总
add_executable(system_health_node
  src/system_health_node.cpp
)
ament_target_dependencies(system_health_node rclcpp std_msgs)

# 转向角反馈（can2）
add_executable(steering_position_node
  src/steering_position_node.cpp
)
target_link_libraries(steering_position_node svtrobo_swerve_motors)
ament_target_dependencies(steering_position_node rclcpp std_msgs)

install(TARGETS
  svtrobo_swerve_motors
  svtrobo_swerve_node
  steering_zero_calibrator
  lift_state_node
  hall_rs485_controller_node
  zlac8015d_rpm_node
  system_health_node
  steering_position_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/servo_feedback.py
  scripts/jc_gimbal_sample.py
  scripts/bgc_gimbal_sample.py
  DESTINATION lib/${PROJECT_NAME}
)

# Optional Tiny-1C telemetry helper. Its private vendor SDK is x86_64-only;
# missing SDK/development dependencies must not prevent robot packages building.
option(SVT_BUILD_TINY1C_CAPTURE "Build the optional Tiny-1C Linux capture helper" ON)
set(TINY1C_WORKSPACE "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(TINY1C_SDK_DIR "${TINY1C_WORKSPACE}/external/tiny1c_sdk")
set(TINY1C_CAPTURE_SOURCE "${TINY1C_WORKSPACE}/scripts/tiny1c_sdk_capture.c")
if(SVT_BUILD_TINY1C_CAPTURE
   AND CMAKE_SYSTEM_NAME STREQUAL "Linux"
   AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|amd64|AMD64)$"
   AND EXISTS "${TINY1C_SDK_DIR}/libiruvc.so"
   AND EXISTS "${TINY1C_SDK_DIR}/libiruvc.h"
   AND EXISTS "${TINY1C_CAPTURE_SOURCE}")
  find_package(Threads QUIET)
  find_package(PkgConfig QUIET)
  if(PkgConfig_FOUND)
    pkg_check_modules(TINY1C_USB QUIET IMPORTED_TARGET libusb-1.0)
  endif()
  if(Threads_FOUND AND TARGET PkgConfig::TINY1C_USB)
    add_library(tiny1c_vendor_sdk SHARED IMPORTED)
    set_target_properties(tiny1c_vendor_sdk PROPERTIES
      IMPORTED_LOCATION "${TINY1C_SDK_DIR}/libiruvc.so")
    add_executable(tiny1c_capture "${TINY1C_CAPTURE_SOURCE}")
    target_include_directories(tiny1c_capture PRIVATE "${TINY1C_SDK_DIR}")
    target_compile_definitions(tiny1c_capture PRIVATE _DEFAULT_SOURCE)
    target_link_libraries(tiny1c_capture PRIVATE
      tiny1c_vendor_sdk PkgConfig::TINY1C_USB Threads::Threads ${CMAKE_DL_LIBS})
    set_target_properties(tiny1c_capture PROPERTIES
      C_STANDARD 11
      C_STANDARD_REQUIRED YES
      C_EXTENSIONS NO
      ENABLE_EXPORTS YES
      BUILD_RPATH "${TINY1C_SDK_DIR}"
      INSTALL_RPATH "\$ORIGIN/../tiny1c_sdk")
    install(TARGETS tiny1c_capture RUNTIME DESTINATION lib/${PROJECT_NAME})
    install(FILES "${TINY1C_SDK_DIR}/libiruvc.so" DESTINATION lib/tiny1c_sdk)
    message(STATUS "Tiny-1C capture helper enabled (private x86_64 SDK)")
  else()
    message(STATUS "Skipping optional Tiny-1C capture: Threads or libusb-1.0 development files unavailable")
  endif()
else()
  message(STATUS "Skipping optional Tiny-1C capture: disabled, unsupported platform, or SDK/source unavailable")
endif()

# 车机看板：静态页 + HTTP 服务（bringup 可一并启动）
set(WEB_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../web")
install(DIRECTORY
  ${WEB_SRC}/css
  ${WEB_SRC}/js
  ${WEB_SRC}/images
  DESTINATION share/${PROJECT_NAME}/web
)
install(FILES ${WEB_SRC}/index.html
  DESTINATION share/${PROJECT_NAME}/web
)
install(PROGRAMS ${WEB_SRC}/serve.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME web_dashboard_server.py
)

# 遥控器：每个型号独立目录 teleop/<name>/
install(PROGRAMS
  teleop/f710/f710_teleop_node.py
  teleop/ps2/ps2_teleop_node.py
  teleop/multimode/multimode_teleop_node.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY teleop/f710/config
  DESTINATION share/${PROJECT_NAME}/teleop/f710
)
install(DIRECTORY teleop/ps2/config
  DESTINATION share/${PROJECT_NAME}/teleop/ps2
)
install(DIRECTORY teleop/multimode/config
  DESTINATION share/${PROJECT_NAME}/teleop/multimode
)
install(FILES
  teleop/f710/launch/f710_teleop.launch.py
  teleop/ps2/launch/ps2_teleop.launch.py
  teleop/multimode/launch/multimode_teleop.launch.py
  DESTINATION share/${PROJECT_NAME}/launch
)

install(PROGRAMS
  scripts/base_session_guard.py
  scripts/hub_stop.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES teleop/f710/f710_safety.py
  teleop/f710/f710_social.py
  teleop/f710/f710_gui_trial.py
  teleop/f710/f710_motion_plan.py
  DESTINATION lib/${PROJECT_NAME}
)

include(CTest)
if(BUILD_TESTING)
  add_executable(test_steering_prepare test/test_steering_prepare.cpp)
  ament_target_dependencies(test_steering_prepare rclcpp std_msgs geometry_msgs)
  target_compile_options(test_steering_prepare PRIVATE -UNDEBUG)
  add_test(NAME steering_prepare_offline COMMAND test_steering_prepare)
endif()

ament_package()
