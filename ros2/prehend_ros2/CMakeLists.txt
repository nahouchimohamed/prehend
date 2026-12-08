cmake_minimum_required(VERSION 3.16)
project(prehend_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Prefer an installed Prehend package; otherwise use the monorepo headers + version.cpp.
find_package(Prehend QUIET)
if(Prehend_FOUND)
  set(PREHEND_LINK_LIBS prehend::core)
else()
  set(PREHEND_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../..")
  add_library(prehend_core_ros STATIC "${PREHEND_ROOT}/src/version.cpp")
  target_include_directories(prehend_core_ros PUBLIC "${PREHEND_ROOT}/include")
  target_compile_features(prehend_core_ros PUBLIC cxx_std_17)
  set(PREHEND_LINK_LIBS prehend_core_ros)
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/Fk.srv"
  "srv/Ik.srv"
)

add_executable(scara_node src/scara_node.cpp)
ament_target_dependencies(scara_node rclcpp sensor_msgs geometry_msgs std_msgs std_srvs)
target_link_libraries(scara_node ${PREHEND_LINK_LIBS})
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")
target_link_libraries(scara_node "${cpp_typesupport_target}")

add_executable(cell_node src/cell_node.cpp)
ament_target_dependencies(cell_node rclcpp sensor_msgs geometry_msgs std_msgs std_srvs)
target_link_libraries(cell_node ${PREHEND_LINK_LIBS})
target_link_libraries(cell_node "${cpp_typesupport_target}")

install(TARGETS scara_node cell_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(rosidl_default_runtime)
ament_package()
