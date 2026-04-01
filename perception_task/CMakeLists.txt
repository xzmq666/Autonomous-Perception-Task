cmake_minimum_required(VERSION 3.8)
project(perception_task)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(OpenCV REQUIRED)

set(ONNXRUNTIME_DIR ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/onnxruntime)
include_directories(${ONNXRUNTIME_DIR}/include)
link_directories(${ONNXRUNTIME_DIR}/lib)

include_directories(include)

add_executable(virtual_cam src/virtual_cam.cpp)
ament_target_dependencies(virtual_cam
  rclcpp
  sensor_msgs
  cv_bridge
  ament_index_cpp
  OpenCV
)

install(TARGETS
  virtual_cam
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  assets
  DESTINATION share/${PROJECT_NAME}
)


# --- 新增推理节点的编译配置 ---
add_executable(detector_node src/detector_node.cpp)
ament_target_dependencies(detector_node 
  rclcpp 
  sensor_msgs 
  cv_bridge 
  ament_index_cpp 
  OpenCV
)
# 核心：手动链接 thirdparty 里的 onnxruntime 库文件
target_link_libraries(detector_node onnxruntime)

# 安装可执行文件
install(TARGETS detector_node DESTINATION lib/${PROJECT_NAME})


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
