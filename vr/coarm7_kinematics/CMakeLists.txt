cmake_minimum_required(VERSION 3.16)
project(coarm7_kinematics LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(coarm7_dik REQUIRED)
find_package(pinocchio REQUIRED CONFIG)

add_library(coarm7_kinematics SHARED src/tracker.cpp)
target_compile_features(coarm7_kinematics PUBLIC cxx_std_17)
target_include_directories(coarm7_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(coarm7_kinematics PUBLIC coarm7_dik::coarm7_dik
  PRIVATE pinocchio::pinocchio_parsers)
target_link_options(coarm7_kinematics PRIVATE -Wl,--no-undefined)

install(TARGETS coarm7_kinematics EXPORT export_coarm7_kinematics LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_coarm7_kinematics HAS_LIBRARY_TARGET)
ament_export_dependencies(coarm7_dik)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(coarm7_description REQUIRED)
  find_package(coarm7_moveit_config REQUIRED)
  # Pinocchio's dependency search can leave Boost looking for its debug
  # runtime. ROS Humble on Ubuntu ships a single release-runtime variant.
  set(Boost_USE_DEBUG_RUNTIME OFF)
  find_package(moveit_core REQUIRED)
  find_package(srdfdom REQUIRED)
  find_package(urdf REQUIRED)
  find_program(XACRO_EXECUTABLE xacro REQUIRED)
  get_filename_component(description "${coarm7_description_DIR}/.." ABSOLUTE)
  set(fixture "${CMAKE_CURRENT_BINARY_DIR}/coarm7-test.urdf")
  add_custom_command(OUTPUT "${fixture}"
    COMMAND "${XACRO_EXECUTABLE}" "${description}/urdf/coarm7.urdf.xacro"
            backend:=mock -o "${fixture}"
    DEPENDS "${description}/urdf/coarm7.urdf.xacro"
            "${description}/urdf/coarm7.ros2_control.xacro"
            "${description}/config/initial_positions.yaml"
    VERBATIM)
  ament_add_gtest(test_tracker test/test_tracker.cpp "${fixture}")
  get_filename_component(moveit_config "${coarm7_moveit_config_DIR}/.." ABSOLUTE)
  target_compile_definitions(test_tracker PRIVATE
    COARM7_TEST_URDF="${fixture}"
    COARM7_TEST_SRDF="${moveit_config}/config/coarm7.srdf")
  target_link_libraries(test_tracker coarm7_kinematics)
  ament_target_dependencies(test_tracker moveit_core srdfdom urdf)
endif()
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../LICENSE"
        DESTINATION share/${PROJECT_NAME})

ament_package()
