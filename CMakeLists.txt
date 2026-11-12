cmake_minimum_required(VERSION 3.10)
# CLion 自带 CMake 4.x 需要（否则 gtest 子工程配置失败）
set(CMAKE_POLICY_VERSION_MINIMUM 3.5)
project(hero_chassis_controller)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  control_toolbox
  controller_interface
  hardware_interface
  pluginlib
  geometry_msgs
  tf2_ros
  tf2
  nav_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    roscpp
    control_toolbox
    controller_interface
    hardware_interface
    pluginlib
    geometry_msgs
    tf2_ros
    tf2
    nav_msgs

)

include_directories(include ${catkin_INCLUDE_DIRS})

## 控制器插件库（名字与 plugins.xml 里的 lib/libhero_chassis_controller 一致）
add_library(${PROJECT_NAME}
  src/hero_chassis_controller.cpp
)
add_dependencies(${PROJECT_NAME} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp")

install(FILES hero_chassis_controller_plugins.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
