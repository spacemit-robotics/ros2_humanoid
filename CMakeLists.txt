cmake_minimum_required(VERSION 3.12)
project(humanoid)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rtabmap_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_path(ZMQ_INCLUDE_DIR zmq.h REQUIRED)
find_library(ZMQ_LIBRARY zmq REQUIRED)
find_path(NLOHMANN_JSON_INCLUDE_DIR nlohmann/json.hpp REQUIRED)

get_filename_component(HUMANOID_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../.." ABSOLUTE)

find_path(HUMANOID_COMMON_INCLUDE_DIR
  NAMES robot_base.h transport_executor.h
  HINTS
    "$ENV{SDK_ROOT}/output/staging"
    "${HUMANOID_SDK_ROOT}/output/staging"
  PATH_SUFFIXES include
)
find_library(ROBOT_BASE_LIB robot_base
  HINTS
    "$ENV{SDK_ROOT}/output/staging"
    "${HUMANOID_SDK_ROOT}/output/staging"
  PATH_SUFFIXES lib
)
find_library(TRANSPORT_EXECUTOR_LIB transport_executor
  HINTS
    "$ENV{SDK_ROOT}/output/staging"
    "${HUMANOID_SDK_ROOT}/output/staging"
  PATH_SUFFIXES lib
)
find_library(OPERATOR_CLIENT_LIB operator_client
  HINTS
    "$ENV{SDK_ROOT}/output/staging"
    "${HUMANOID_SDK_ROOT}/output/staging"
  PATH_SUFFIXES lib
)

if(NOT HUMANOID_COMMON_INCLUDE_DIR OR NOT ROBOT_BASE_LIB OR
  NOT TRANSPORT_EXECUTOR_LIB OR NOT OPERATOR_CLIENT_LIB)
  message(FATAL_ERROR
    "humanoid_common libraries not found. Build/install application/native/humanoid_common first "
    "and add its install prefix to CMAKE_PREFIX_PATH.")
endif()

get_filename_component(HUMANOID_COMMON_LIB_DIR "${TRANSPORT_EXECUTOR_LIB}" DIRECTORY)

add_executable(g1_cmd_vel_bridge_node src/g1/g1_cmd_vel_bridge_node.cpp)
target_compile_features(g1_cmd_vel_bridge_node PRIVATE cxx_std_17)
target_include_directories(g1_cmd_vel_bridge_node PRIVATE src/common ${HUMANOID_COMMON_INCLUDE_DIR})
ament_target_dependencies(g1_cmd_vel_bridge_node geometry_msgs rclcpp std_msgs)
target_link_libraries(g1_cmd_vel_bridge_node
  ${OPERATOR_CLIENT_LIB} ${ROBOT_BASE_LIB} pthread)
set_target_properties(g1_cmd_vel_bridge_node PROPERTIES
  BUILD_RPATH "${HUMANOID_COMMON_LIB_DIR}"
  INSTALL_RPATH "${HUMANOID_COMMON_LIB_DIR}"
)

add_executable(humanoid_nav_rl_bridge_node src/common/humanoid_nav_rl_bridge_node.cpp)
target_include_directories(humanoid_nav_rl_bridge_node PRIVATE ${HUMANOID_COMMON_INCLUDE_DIR})
ament_target_dependencies(humanoid_nav_rl_bridge_node
  geometry_msgs
  rclcpp
  std_msgs
)
target_link_libraries(humanoid_nav_rl_bridge_node
  ${OPERATOR_CLIENT_LIB}
  ${ROBOT_BASE_LIB}
  pthread
)
set_target_properties(humanoid_nav_rl_bridge_node PROPERTIES
  BUILD_RPATH "${HUMANOID_COMMON_LIB_DIR}"
  INSTALL_RPATH "${HUMANOID_COMMON_LIB_DIR}"
)

# ROS velocity and ZMQ compatibility client for the native operator service.
add_executable(humanoid_cmd_vel_hmi_node
  src/common/humanoid_cmd_vel_hmi_node.cpp
)
target_include_directories(humanoid_cmd_vel_hmi_node PRIVATE
  ${HUMANOID_COMMON_INCLUDE_DIR}
  ${ZMQ_INCLUDE_DIR}
  ${NLOHMANN_JSON_INCLUDE_DIR}
)
ament_target_dependencies(humanoid_cmd_vel_hmi_node
  geometry_msgs
  rclcpp
)
target_link_libraries(humanoid_cmd_vel_hmi_node
  ${OPERATOR_CLIENT_LIB}
  ${ROBOT_BASE_LIB}
  ${ZMQ_LIBRARY}
  pthread
)
set_target_properties(humanoid_cmd_vel_hmi_node PROPERTIES
  BUILD_RPATH "${HUMANOID_COMMON_LIB_DIR}"
  INSTALL_RPATH "${HUMANOID_COMMON_LIB_DIR}"
)

set(HUMANOID_TRANSPORT_PACKET_DIR
  "${HUMANOID_SDK_ROOT}/application/native/humanoid_common/src/transport/transport_executor"
)
add_executable(humanoid_head_tf_node src/linglong/humanoid_head_tf_node.cpp)
target_include_directories(humanoid_head_tf_node PRIVATE
  ${HUMANOID_COMMON_INCLUDE_DIR}
  ${HUMANOID_TRANSPORT_PACKET_DIR}
)
set_property(SOURCE src/linglong/humanoid_head_tf_node.cpp APPEND PROPERTY
  OBJECT_DEPENDS "${HUMANOID_TRANSPORT_PACKET_DIR}/transport_packet.h"
)
ament_target_dependencies(humanoid_head_tf_node
  geometry_msgs
  rclcpp
  tf2_ros
)
target_link_libraries(humanoid_head_tf_node
  ${ROBOT_BASE_LIB}
  pthread
  rt
)
set_target_properties(humanoid_head_tf_node PROPERTIES
  BUILD_RPATH "${HUMANOID_COMMON_LIB_DIR}"
  INSTALL_RPATH "${HUMANOID_COMMON_LIB_DIR}"
)

add_executable(g1_body_tf_node src/g1/g1_body_tf_node.cpp)
target_compile_features(g1_body_tf_node PRIVATE cxx_std_17)
target_include_directories(g1_body_tf_node PRIVATE src/common ${HUMANOID_COMMON_INCLUDE_DIR})
ament_target_dependencies(g1_body_tf_node geometry_msgs rclcpp tf2 tf2_ros)
target_link_libraries(g1_body_tf_node ${OPERATOR_CLIENT_LIB} pthread)
set_target_properties(g1_body_tf_node PROPERTIES
  BUILD_RPATH "${HUMANOID_COMMON_LIB_DIR}"
  INSTALL_RPATH "${HUMANOID_COMMON_LIB_DIR}"
)

add_executable(tf_to_odom_node src/common/tf_to_odom_node.cpp)
ament_target_dependencies(tf_to_odom_node
  nav_msgs
  rclcpp
  tf2
  tf2_ros
)

add_executable(fastlio_odom_converter_node src/g1/fastlio_odom_converter_node.cpp)
target_compile_features(fastlio_odom_converter_node PRIVATE cxx_std_17)
ament_target_dependencies(fastlio_odom_converter_node
  rclcpp
  geometry_msgs
  nav_msgs
  tf2_ros
)

# The simulator exports its own controller from libg1_omni_controller in the same SDK prefix.
add_library(humanoid_g1_omni_controller SHARED src/g1/g1_omni_controller.cpp)
target_compile_features(humanoid_g1_omni_controller PRIVATE cxx_std_17)
ament_target_dependencies(humanoid_g1_omni_controller
  geometry_msgs nav2_core nav2_costmap_2d nav2_util nav_msgs pluginlib
  rclcpp rclcpp_lifecycle tf2 tf2_geometry_msgs tf2_ros)
pluginlib_export_plugin_description_file(nav2_core g1_omni_controller.xml)
install(TARGETS humanoid_g1_omni_controller LIBRARY DESTINATION lib)

add_executable(g1_localization_node src/g1/g1_localization_node.cpp)
target_compile_features(g1_localization_node PRIVATE cxx_std_17)
ament_target_dependencies(g1_localization_node geometry_msgs rcl_interfaces rclcpp rtabmap_msgs std_msgs std_srvs)

add_subdirectory(web/g1)

install(TARGETS g1_cmd_vel_bridge_node humanoid_nav_rl_bridge_node humanoid_cmd_vel_hmi_node
  humanoid_head_tf_node g1_body_tf_node tf_to_odom_node fastlio_odom_converter_node g1_localization_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/g1/g1_nav2_startup.py
  scripts/linglong/asr_action_control.py
  scripts/linglong/asr_action_control_websocket.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES scripts/common/asr_backend.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY assets/common/
  DESTINATION lib/${PROJECT_NAME}/assets
)

# Keep the installed ROS resource paths stable across source reorganization.
install(DIRECTORY config/g1/ config/linglong/
  DESTINATION share/${PROJECT_NAME}/config
)
install(DIRECTORY launch/g1/ launch/linglong/
  DESTINATION share/${PROJECT_NAME}/launch
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)
install(FILES README.md README_linglong.md README_g1.md
  DESTINATION share/${PROJECT_NAME}
)
install(FILES scripts/README.md
  DESTINATION share/${PROJECT_NAME}/scripts
)
foreach(group common g1 linglong)
  install(FILES scripts/${group}/README.md
    DESTINATION share/${PROJECT_NAME}/scripts/${group}
  )
endforeach()
install(FILES scripts/linglong/ZMQ_ACTIONS.md
  DESTINATION share/${PROJECT_NAME}/scripts/linglong
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  add_executable(test_g1_omni_controller tests/g1/test_g1_omni_controller.cpp)
  target_compile_features(test_g1_omni_controller PRIVATE cxx_std_17)
  target_include_directories(test_g1_omni_controller PRIVATE src/g1)
  ament_target_dependencies(test_g1_omni_controller geometry_msgs nav2_costmap_2d)
  add_test(NAME g1_omni_controller COMMAND test_g1_omni_controller)
  ament_add_pytest_test(g1_nav2_startup tests/g1/test_g1_nav2_startup.py
    TIMEOUT 45 ENV "ROS_LOCALHOST_ONLY=1")
  ament_add_pytest_test(g1_localization tests/g1/test_g1_localization.py
    TIMEOUT 45
    ENV "G1_LOCALIZATION_EXECUTABLE=$<TARGET_FILE:g1_localization_node>" "ROS_LOCALHOST_ONLY=1"
  )
  ament_add_pytest_test(g1_web web/g1/tests/test_console.py
    TIMEOUT 80
    ENV "G1_WEB_EXECUTABLE=$<TARGET_FILE:g1_navigation_web>" "ROS_LOCALHOST_ONLY=1"
  )
  ament_add_pytest_test(fastlio_odom_converter tests/g1/test_fastlio_odom_converter.py
    TIMEOUT 40
    ENV "FASTLIO_ODOM_EXECUTABLE=$<TARGET_FILE:fastlio_odom_converter_node>"
  )
  ament_add_pytest_test(g1_cmd_vel tests/g1/test_g1_cmd_vel.py
    TIMEOUT 30
    ENV "G1_CMD_VEL_EXECUTABLE=$<TARGET_FILE:g1_cmd_vel_bridge_node>" "ROS_LOCALHOST_ONLY=1"
  )
  ament_add_pytest_test(g1_body_tf tests/g1/test_g1_body_tf.py
    TIMEOUT 40
    ENV
      "G1_BODY_TF_EXECUTABLE=$<TARGET_FILE:g1_body_tf_node>"
      "G1_TF_MODEL=${HUMANOID_SDK_ROOT}/application/native/humanoid_unitree_g1/resources/urdf/g1_29dof_rev_1_0.urdf"
  )
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  # scripts/lint/lint_cpp.sh enforces the repository's four-space C++ style.
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
