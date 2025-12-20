cmake_minimum_required(VERSION 3.10)
project(leg_ctrl_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
#find_package(wquad_msgs REQUIRED)
find_package(ecat_common REQUIRED)

link_directories(/usr/local/etherlab/lib)

include_directories(
  include/actuator/ismc_ecat/
  include/leg_ctrl_node/
  include/lwlog/
)

set(PROJECT_SOURCE
  src/actuator/ismc_ecat/ecat_cstruct.c
  src/actuator/ismc_ecat/ismc_ecat.c
  src/leg_ctrl_node/leg_ctrl_node.cpp
  src/main.cpp
)

add_executable(leg_ctrl_node ${PROJECT_SOURCE})
ament_target_dependencies(leg_ctrl_node 
  rclcpp
#  wquad_msgs
  ecat_common
)
target_link_libraries(leg_ctrl_node ethercat pthread)

install(TARGETS leg_ctrl_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
