cmake_minimum_required(VERSION 3.8)
project(mobile_manipulator_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(joint_limiter 
  src/joint_limiter.cpp
)
target_compile_features(joint_limiter PUBLIC cxx_std_17)
target_include_directories(joint_limiter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>  
)

add_library(joint_controller_lib
  src/joint_controller_node.cpp
)
target_link_libraries(joint_controller_lib
  joint_limiter
)
ament_target_dependencies(joint_controller_lib
  rclcpp
  sensor_msgs
  std_msgs
)

add_executable(joint_controller_node
  src/joint_controller_main.cpp
)
target_link_libraries(joint_controller_node
  joint_controller_lib
)

install(TARGETS joint_limiter
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS joint_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_joint_limiter test/test_joint_limiter.cpp)
  if(TARGET test_joint_limiter)
    target_link_libraries(test_joint_limiter joint_limiter)
  endif()

  ament_add_gtest(test_joint_controller_node test/test_joint_controller_node.cpp)
  if(TARGET test_joint_controller_node)
    target_link_libraries(test_joint_controller_node joint_controller_lib)
    target_compile_definitions(test_joint_controller_node PRIVATE
      FRANKA_CONFIG_PATH="${CMAKE_CURRENT_SOURCE_DIR}/config/franka_joint_limits.yaml")
  endif()
endif()

ament_package()
