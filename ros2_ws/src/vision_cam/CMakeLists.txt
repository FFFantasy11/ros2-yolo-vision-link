# ============================================================================
# vision_cam 的构建脚本（CMake，ROS 2 的 ament_cmake 体系）
# ============================================================================
# 这个文件的作用：告诉编译器"要编哪些源文件、依赖什么库、产物装到哪"。
# 改了源文件不用动它；新增 .cpp 文件才需要改。
#
# colcon build 时它会被执行，产物落在 ros2_ws/{build,install}/ 下。
# ============================================================================

# CMake 最低版本。ROS 2 Jazzy 要求 >= 3.16，写低了 colcon 会警告
cmake_minimum_required(VERSION 3.16)

# project(包名 语言)。CXX 表示这是 C++ 项目（纯 C++ 不需要 C）
project(vision_cam CXX)

# ---- C++ 标准 ----
# 用 C++17：结构化绑定、std::optional 等特性在这里用得到（v4l2_controls.cpp 用了结构化绑定）
# if(NOT ...) 的写法是为了让外部通过 -DCMAKE_CXX_STANDARD=20 覆盖时不冲突
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)   # 编译器不支持 17 就直接报错，而不是降级
endif()

# ---- 编译选项 ----
# -O2            优化：视频热路径，这行能让 CPU 占用明显下降
# -Wall -Wextra  开警告，能提前发现类型转换、未使用变量之类的问题
# -Wno-unused-parameter  关掉"参数未使用"警告：ROS 回调签名常带用不到的参数
if(CMAKE_COMPILER_IS_GNUCXX)
  add_compile_options(-O2 -Wall -Wextra -Wno-unused-parameter)
endif()

# ---- 找依赖 ----
# 每一个 find_package 对应一个必须在系统里装好的包，缺了会在 configure 阶段就报错
find_package(ament_cmake REQUIRED)      # ROS 2 的构建系统本身
find_package(rclcpp REQUIRED)           # C++ 客户端库：节点、发布者、参数、日志
find_package(sensor_msgs REQUIRED)      # 消息类型包：CompressedImage 定义在这里
# OpenCV 只声明用到的四个组件，比整包查找快，也能避免链接多余库：
#   core      cv::Mat 等基础数据结构
#   imgproc   图像处理（本包没直接调，cv::Mat 的构造会间接依赖）
#   imgcodecs cv::imencode / cv::IMWRITE_JPEG_QUALITY（JPEG 编码）
#   videoio   cv::VideoCapture（打开摄像头）
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)

# ---- 生成可执行文件 ----
# 两个 .cpp 编成一个叫 cam_node 的程序。
# v4l2_controls.cpp 一起编进来而不是做成独立库：整个包只有这一个使用者，
# 做库反而多一层配置。
add_executable(cam_node
  src/cam_node.cpp
  src/v4l2_controls.cpp
)

# ---- 头文件路径 ----
# BUILD_INTERFACE 生成器表达式：只在"编译本项目"时加这个路径，
# 别人通过 find_package 引用本包时不会带出去（本包不对外提供头文件）。
# ${OpenCV_INCLUDE_DIRS} 是 OpenCV 的 include 目录，必须有，否则找不到 opencv2/*.hpp
target_include_directories(cam_node PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${OpenCV_INCLUDE_DIRS}
)

# ---- 链接库 ----
# rclcpp::rclcpp         ROS 2 C++ 库（带上了它自己的依赖）
# ${sensor_msgs_TARGETS} 消息类型对应的库（ROS 2 自动生成的变量）
# ${OpenCV_LIBS}         上面四个组件对应的 .so
target_link_libraries(cam_node
  rclcpp::rclcpp
  ${sensor_msgs_TARGETS}
  ${OpenCV_LIBS}
)

# ---- 安装规则 ----
# DESTINATION lib/${PROJECT_NAME}：装到 install/vision_cam/lib/vision_cam/cam_node。
# 这是 ROS 2 可执行文件的约定位置，ros2 run 就是按这个路径找的。
install(TARGETS cam_node DESTINATION lib/${PROJECT_NAME})

# 配置和 launch 文件装到 share/ 下，运行时可被 get_package_share_directory() 找到。
# 注意：--symlink-install 时这里是软链接，改 yaml 立即生效，不必重新编译。
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# 必须放在最后：生成 ament 的索引文件，把本包注册到 ROS 2 的包索引里。
# 少了这行，colcon build 能过，但 ros2 run 会说"找不到包"。
ament_package()
