cmake_minimum_required(VERSION 3.8)
project(lab4_testing_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

include_directories(include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  find_package(rtest REQUIRED)

  # Завдання 4.1: Модульні тести фільтра (GTest)
  ament_add_gtest(test_low_pass_filter test/test_low_pass_filter.cpp)
  ament_target_dependencies(test_low_pass_filter rclcpp std_msgs)

  # Завдання 4.2.1: Юніт-тест MockHardwareLogger (GMock)
  ament_add_gmock(test_hardware_logger_mock test/test_hardware_logger_mock.cpp)
  ament_target_dependencies(test_hardware_logger_mock rclcpp std_msgs std_srvs)

  # Завдання 4.2.2: Детерміновані тести вузла батареї (GMock + rtest)
  add_executable(test_battery_monitor test/test_battery_monitor.cpp)
  ament_target_dependencies(test_battery_monitor rclcpp std_msgs std_srvs)
  target_link_libraries(test_battery_monitor
    rtest::publisher_mock
    rtest::subscription_mock
    rtest::service_mock
    rtest::timer_mock
    rtest::rtest_common
  )
  ament_add_test(test_battery_monitor
    COMMAND $<TARGET_FILE:test_battery_monitor> --gtest_output=xml:${CMAKE_CURRENT_BINARY_DIR}/test_results/${PROJECT_NAME}/test_battery_monitor.xml
  )
endif()

ament_package()
