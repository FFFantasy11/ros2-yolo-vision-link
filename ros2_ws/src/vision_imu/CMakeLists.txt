# ============================================================================
# vision_imu 的构建脚本（CMake，ROS 2 的 ament_cmake 体系）
# ============================================================================
# 结构照抄 vision_cam，只改包名、源文件和依赖：
#   不需要 OpenCV，也不需要 V4L2——I2C 访问只用 Linux 系统头文件。
#
# 产物：install/vision_imu/lib/vision_imu/imu_node
# ============================================================================

cmake_minimum_required(VERSION 3.16)

project(vision_imu CXX)

# C++17：后面用了 std::optional 与结构化绑定（I2C_RDWR 的参数组装）
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# -O2：100Hz 的读取循环很轻，但仍值得开优化，IOCTL 之间的算术不该成为瓶颈
# -Wall -Wextra：能提前抓出 int16 移位、窄化转换这类容易出错的写法
if(CMAKE_COMPILER_IS_GNUCXX)
  add_compile_options(-O2 -Wall -Wextra -Wno-unused-parameter)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)       # 节点、定时器、发布者、参数、日志
find_package(sensor_msgs REQUIRED)  # sensor_msgs/msg/Imu

add_executable(imu_node
  src/imu_node.cpp
)

# 没有 include/ 目录：本包不对外提供头文件，全部逻辑在单个 .cpp 内。
target_link_libraries(imu_node
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

install(TARGETS imu_node DESTINATION lib/${PROJECT_NAME})

# yaml 与 launch 装到 share/，运行时能被 get_package_share_directory() 找到
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
