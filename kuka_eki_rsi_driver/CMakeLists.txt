cmake_minimum_required(VERSION 3.16)
project(kuka_eki_rsi_driver)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(kuka_external_control_sdk_iiqka2_eki_rsi REQUIRED)
find_package(kuka_drivers_core REQUIRED)
find_package(kuka_rsi_driver REQUIRED)
find_package(pluginlib REQUIRED)

add_library(${PROJECT_NAME} SHARED src/hardware_interface_eki_rsi.cpp)
target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)
target_include_directories(${PROJECT_NAME} PRIVATE include)
target_link_libraries(
  ${PROJECT_NAME}
  PRIVATE
    hardware_interface::hardware_interface
    Kroshu::kuka_external_control_sdk_iiqka2_eki_rsi
    kuka_drivers_core::kuka_drivers_core
    kuka_rsi_driver::kuka_rsi_driver
    pluginlib::pluginlib
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
endif()

pluginlib_export_plugin_description_file(hardware_interface eki_rsi_hardware_interface.xml)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_eki_rsi_link_failure test/test_eki_rsi_link_failure.cpp)
  target_include_directories(test_eki_rsi_link_failure PRIVATE include)
  target_link_libraries(test_eki_rsi_link_failure ${PROJECT_NAME})
  ament_target_dependencies(
    test_eki_rsi_link_failure
    hardware_interface
    kuka_external_control_sdk_iiqka2_eki_rsi
    kuka_drivers_core
    kuka_rsi_driver
  )
  add_launch_test(test/test_driver_startup_eki_rsi.py)
  add_launch_test(test/test_driver_activation_eki_rsi.py TIMEOUT 120)
  add_launch_test(test/test_plugin_initialization.py)
endif()

ament_package()
