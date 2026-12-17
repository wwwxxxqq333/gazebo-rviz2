cmake_minimum_required(VERSION 3.8)
project(airy_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Airy perception node, teleop and multimode dispatcher
install(PROGRAMS
  scripts/airy_pointcloud_filter.py
  scripts/airy_multimode_dispatcher.py
  scripts/airy_teleop.py
  scripts/save_slam_map.py
  DESTINATION lib/${PROJECT_NAME}
)

# launch files, Nav2 params, RViz config, maps and worlds
install(
  DIRECTORY launch config worlds
  DESTINATION share/${PROJECT_NAME}
  PATTERN "*.pyc" EXCLUDE
)

ament_package()
