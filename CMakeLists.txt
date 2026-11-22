cmake_minimum_required(VERSION 3.8)
project(robomini_autoaim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(robomini_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/TargetObservation.msg"
  "msg/RuneObservation.msg"
  "msg/AimStatus.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

# ---------------------------------------------------------------------------
# 核心算法库（不依赖 ROS，可单独做单元测试）
# ---------------------------------------------------------------------------
add_library(robomini_autoaim_core SHARED
  src/kinematics.cpp
  src/light_detector.cpp
  src/pose_solver.cpp
  src/aim_controller.cpp
)
target_include_directories(robomini_autoaim_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(robomini_autoaim_core PUBLIC ${OpenCV_LIBS})
target_link_libraries(robomini_autoaim_core PRIVATE rclcpp::rclcpp)

# ---------------------------------------------------------------------------
# 自瞄主节点
# ---------------------------------------------------------------------------
add_executable(autoaim_node src/autoaim_node.cpp)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(autoaim_node
  robomini_autoaim_core
  ${cpp_typesupport_target}
)
ament_target_dependencies(autoaim_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  builtin_interfaces
  cv_bridge
  robomini_interfaces
)

# ---------------------------------------------------------------------------
# 相机显示/录制节点
# ---------------------------------------------------------------------------
add_executable(camera_view_node src/camera_view_node.cpp)
ament_target_dependencies(camera_view_node
  rclcpp
  sensor_msgs
  cv_bridge
)
target_link_libraries(camera_view_node ${OpenCV_LIBS})

# ---------------------------------------------------------------------------
# 离线测试可执行文件（可选）
# ---------------------------------------------------------------------------
if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/test/test_kinematics.cpp)
  add_executable(test_kinematics test/test_kinematics.cpp)
  target_link_libraries(test_kinematics robomini_autoaim_core)
  add_test(NAME test_kinematics COMMAND test_kinematics)
endif()

install(TARGETS
  autoaim_node
  camera_view_node
  robomini_autoaim_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

ament_export_include_directories(include)
ament_export_libraries(robomini_autoaim_core)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
