cmake_minimum_required(VERSION 3.8)
project(husky_nav2)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps scripts
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/fixposition_remap_bridge.py
  scripts/nav2_lifecycle_up.py
  scripts/scan_merger.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
