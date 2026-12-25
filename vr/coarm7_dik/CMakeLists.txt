cmake_minimum_required(VERSION 3.16)
project(coarm7_dik LANGUAGES CXX)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(eiquadprog REQUIRED CONFIG)

add_library(coarm7_dik SHARED src/differential_ik.cpp)
target_compile_features(coarm7_dik PUBLIC cxx_std_17)
target_include_directories(coarm7_dik PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(coarm7_dik PUBLIC Eigen3::Eigen eiquadprog::eiquadprog)
target_link_options(coarm7_dik PRIVATE -Wl,--no-undefined)

install(TARGETS coarm7_dik EXPORT export_coarm7_dik LIBRARY DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_coarm7_dik HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 eiquadprog)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_differential_ik test/test_differential_ik.cpp)
  target_link_libraries(test_differential_ik coarm7_dik)
endif()
install(FILES "${CMAKE_CURRENT_SOURCE_DIR}/../../LICENSE"
        DESTINATION share/${PROJECT_NAME})

ament_package()
