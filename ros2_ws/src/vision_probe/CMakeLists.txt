# ============================================================================
# vision_probe：链路探针（主机端，C++）
#
# 只订阅 /image_raw/compressed 做统计，不推理、不出图、不依赖 torch。
# 用途是回答「这条链路到底有多快」——帧率、带宽、帧间隔分位、端到端延迟。
# ============================================================================

# CMake 最低版本。ROS 2 Jazzy 官方要求 3.16，Ubuntu 24.04 自带 3.28。
cmake_minimum_required(VERSION 3.16)

# 项目名必须与 package.xml 里的 <name> 完全一致，否则 ament 找不到包。
# CXX 表示只启用 C++ 编译（不探测 C 编译器）。
project(vision_probe CXX)

# ---- C++ 标准 --------------------------------------------------------------
# 用 C++17：要 std::optional、结构化绑定、std::chrono 的 literals。
# 判断 NOT 是为了尊重外部传入的 -DCMAKE_CXX_STANDARD=xx。
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)   # 编译器达不到 17 就直接报错，不要静默降级
endif()

if(CMAKE_COMPILER_IS_GNUCXX)
  # -O2         ：这里是纯统计循环，优化收益明显（探针本身不能成为瓶颈）
  # -Wall -Wextra：把可疑写法都报出来
  # -Wno-unused-parameter：ROS 回调签名固定带参数，有的用不上，避免刷屏
  add_compile_options(-O2 -Wall -Wextra -Wno-unused-parameter)
endif()

# ---- 找依赖 -----------------------------------------------------------------
# ament_cmake 提供 install()/ament_package() 等宏，任何 ament_cmake 包都要有。
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)            # ROS 2 C++ 客户端库
find_package(sensor_msgs REQUIRED)       # 用 sensor_msgs/msg/CompressedImage

# ---- 可执行文件 -------------------------------------------------------------
add_executable(probe_node src/probe_node.cpp)

# 链接依赖。rclcpp 用现代写法 rclcpp::rclcpp；
# sensor_msgs 用 ${sensor_msgs_TARGETS}——消息包导出的是「目标列表」而不是单个
# 目标名，写死 sensor_msgs::sensor_msgs 在部分版本上会找不到。
target_link_libraries(probe_node
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
)

# 装到 lib/<包名>/ 下，这是 ROS 2 的固定约定：
#   ros2 run vision_probe probe_node
# 就是按 install/lib/vision_probe/probe_node 这个路径去找的。
# 写到 bin/ 也能跑，但 ros2 run 找不到。
install(TARGETS probe_node DESTINATION lib/${PROJECT_NAME})

# 收尾：注册包、导出依赖、生成 ament 索引。必须在文件最后一行。
ament_package()
