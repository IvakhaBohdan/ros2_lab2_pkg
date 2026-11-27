cmake_minimum_required(VERSION 3.8)
project(lab4_testing)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# Продакшн-компонент моніторингу батареї (Завдання 4.2)
add_library(battery_monitor_component SHARED src/battery_monitor.cpp)
target_include_directories(battery_monitor_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(battery_monitor_component PUBLIC
  rclcpp::rclcpp
  ${std_msgs_TARGETS}
  ${std_srvs_TARGETS}
)

install(TARGETS
  battery_monitor_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(rtest REQUIRED)

  # 1. Тест GTest + Death Tests (Завдання 4.1)
  ament_add_gtest(test_low_pass_filter test/test_low_pass_filter.cpp)
  target_include_directories(test_low_pass_filter PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  )
  target_compile_options(test_low_pass_filter PRIVATE -UNDEBUG)
  ament_target_dependencies(test_low_pass_filter
    rclcpp
    std_msgs
  )

  # 2. Генерація test doubles для rtest та GMock-тести (Завдання 4.2)
  test_tools_add_doubles(battery_monitor_component
    AMENT_DEPENDENCIES
      rclcpp::rclcpp
      ${std_msgs_TARGETS}
      ${std_srvs_TARGETS}
  )

  ament_add_gmock(test_battery_monitor test/test_battery_monitor.cpp)
  target_include_directories(test_battery_monitor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_link_libraries(test_battery_monitor
    ${PROJECT_NAME}::battery_monitor_component_test_doubles
  )
endif()

ament_package()
