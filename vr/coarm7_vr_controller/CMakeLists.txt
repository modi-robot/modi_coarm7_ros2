cmake_minimum_required(VERSION 3.16)
project(coarm7_vr_controller)
find_package(ament_cmake REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
set(deps urdf controller_interface rclcpp rclcpp_lifecycle realtime_tools pluginlib
    vr_teleop_msgs std_msgs rclcpp_action control_msgs)
foreach(dep IN LISTS deps)
  find_package(${dep} REQUIRED)
endforeach()
find_package(coarm7_kinematics REQUIRED)
add_library(coarm7_vr_controller SHARED src/controller.cpp)
target_compile_features(coarm7_vr_controller PUBLIC cxx_std_17)
target_compile_options(coarm7_vr_controller PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(coarm7_vr_controller ${deps})
target_link_libraries(coarm7_vr_controller coarm7_kinematics::coarm7_kinematics yaml-cpp Threads::Threads)
pluginlib_export_plugin_description_file(controller_interface plugins.xml)
install(TARGETS coarm7_vr_controller LIBRARY DESTINATION lib)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/mode scripts/scene_guard DESTINATION lib/${PROJECT_NAME})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_fake_tracking_mode test/test_fake_tracking_mode.py TIMEOUT 60)
  find_package(coarm7_description REQUIRED)
  find_program(XACRO_EXECUTABLE xacro REQUIRED)
  get_filename_component(description "${coarm7_description_DIR}/.." ABSOLUTE)
  set(fixture "${CMAKE_CURRENT_BINARY_DIR}/motion.urdf")
  add_custom_command(OUTPUT "${fixture}"
    COMMAND "${XACRO_EXECUTABLE}" "${description}/urdf/coarm7.urdf.xacro"
            backend:=mock -o "${fixture}"
    DEPENDS "${description}/urdf/coarm7.urdf.xacro"
            "${description}/urdf/coarm7.ros2_control.xacro"
            "${description}/config/initial_positions.yaml" VERBATIM)
  ament_add_gtest(test_drive_trace test/test_drive_trace.cpp)
  target_compile_features(test_drive_trace PRIVATE cxx_std_17)
  target_include_directories(test_drive_trace PRIVATE src)
  target_link_libraries(test_drive_trace Threads::Threads)
  ament_add_gtest(test_pose_prediction test/test_pose_prediction.cpp test/test_real_motion.cpp
                  test/test_motion.cpp test/test_servo_envelope.cpp "${fixture}")
  target_compile_definitions(test_pose_prediction PRIVATE COARM7_TEST_URDF="${fixture}")
  target_include_directories(test_pose_prediction PRIVATE src)
  target_link_libraries(test_pose_prediction coarm7_kinematics::coarm7_kinematics)
endif()
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../LICENSE"
        DESTINATION share/${PROJECT_NAME})

ament_package()
