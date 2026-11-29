// ============================================================================
// v4l2_controls.cpp —— 用 ioctl 直接写摄像头控件的实现
// ============================================================================
//
// 【V4L2 控件是怎么工作的】
//
// 每个可调参数（曝光、增益…）都有一个 32 位的 ID。要改它，需要：
//   1. 用 open() 拿到设备文件描述符（fd）
//   2. 填一个 v4l2_control 结构体 { id, value }
//   3. 调 ioctl(fd, VIDIOC_S_CTRL, &c)   S = Set
//   4. 想读取就用 ioctl(fd, VIDIOC_G_CTRL, &c)   G = Get
//
// 就这三步，没有任何魔法。整个文件的复杂度都花在"怎么知道写成功了"。
// ============================================================================

#include "vision_cam/v4l2_controls.hpp"

// Linux 系统头：只有 Linux 才有 V4L2，这也是本包只能在 Pi/主机上编译的原因
#include <fcntl.h>              // open()、O_RDWR、O_NONBLOCK
#include <linux/videodev2.h>    // V4L2 全部结构体与常量（v4l2_control、V4L2_CID_*、VIDIOC_S_CTRL）
#include <sys/ioctl.h>          // ioctl()：向设备发控制命令
#include <unistd.h>             // close()

#include <cerrno>    // errno、EINVAL
#include <cstring>   // strerror()：把 errno 翻成人话
#include <utility>   // std::pair
#include <vector>    // 待写入计划表

#include <rclcpp/logging.hpp>   // RCLCPP_WARN：不依赖节点对象也能打日志

namespace vision_cam
{
namespace   // 匿名命名空间：下面两个函数只在本文件可见（等价于 static）
{

/// 单控件写入。返回 0 成功，否则返回 errno 方便定位（EINVAL = 该模组没有这个控件）。
int set_ctrl(int fd, uint32_t id, int32_t value)
{
  v4l2_control c{};    // 花括号初始化：把结构体清零，避免垃圾值被当成有效字段
  c.id = id;
  c.value = value;
  if (::ioctl(fd, VIDIOC_S_CTRL, &c) == 0) {   // 成功时 ioctl 返回 0
    return 0;
  }
  // 失败时 ioctl 返回 -1，真正的错误码在全局变量 errno 里。
  // 这里把 errno 带出去，让调用方能区分"不支持这个控件"和"别的问题"。
  return errno == 0 ? -1 : errno;
}

/// 写入并回读，确认驱动真的接受了这个值（有些驱动会静默截断到合法范围）。
bool get_ctrl(int fd, uint32_t id, int32_t * out)
{
  v4l2_control c{};
  c.id = id;
  if (::ioctl(fd, VIDIOC_G_CTRL, &c) != 0) {   // G = Get
    return false;
  }
  *out = c.value;   // 通过指针带出，函数本身只返回成功与否
  return true;
}

}  // namespace

// ============================================================================
// 对外的唯一入口：把计划表里的控件逐个写下去
// ============================================================================
int apply_controls(const std::string & device, const V4l2ControlSet & ctl)
{
  // 为什么另开一个 fd 而不是复用 VideoCapture 的：
  //   cv::VideoCapture 不暴露内部文件描述符，而 V4L2 控件是"设备级状态"，
  //   同一个 /dev/video0 再开一个 fd 写进去，效果和作用在第一个 fd 上完全一样。
  // O_NONBLOCK：只做 ioctl，不想在读上被卡住。
  const int fd = ::open(device.c_str(), O_RDWR | O_NONBLOCK);
  if (fd < 0) {
    RCLCPP_WARN(
      rclcpp::get_logger("vision_cam"), "打开 %s 失败（%s），跳过控件下发",
      device.c_str(), std::strerror(errno));   // strerror 把 errno 翻成 "Permission denied" 之类
    return -1;
  }

  // ---- 先把要写的控件排成一张计划表 ----
  // 为什么用表而不是一句一句 ioctl：顺序在这里被代码结构固定住了（见下面注释），
  // 而且失败时能统一处理、统一打印是哪个 ID 出的问题。
  std::vector<std::pair<uint32_t, int32_t>> plan;   // (控件ID, 目标值)

  // 第 1 步：关掉"动态降帧"。
  // V4L2_CID_EXPOSURE_AUTO_PRIORITY 是 UVC 摄像头特有的：值为 1 时驱动允许
  // 为了让曝光更准而主动降低帧率。关掉它，帧率才稳定。
  if (ctl.dynamic_framerate_off) {
    plan.emplace_back(V4L2_CID_EXPOSURE_AUTO_PRIORITY, 0);
  }
  // 第 2 步：切成手动曝光。
  // 必须先做这步，否则第 3 步写进去的曝光时间会被自动曝光立刻覆盖。
  if (ctl.manual_exposure) {
    plan.emplace_back(V4L2_CID_EXPOSURE_AUTO, V4L2_EXPOSURE_MANUAL);
  }
  // 第 3 步：写曝光时间。单位 100µs，100 就是 10ms。
  // 负值表示"不改"，所以用 >=0 判断（0 是合法值：最短曝光）。
  if (ctl.exposure >= 0) {
    plan.emplace_back(V4L2_CID_EXPOSURE_ABSOLUTE, ctl.exposure);
  }
  // 第 4 步：增益。没有 gain 控件的模组会返回 EINVAL，不算错误。
  if (ctl.gain >= 0) {
    plan.emplace_back(V4L2_CID_GAIN, ctl.gain);
  }
  // 亮度：无条件写入（0 也是有效值）
  plan.emplace_back(V4L2_CID_BRIGHTNESS, ctl.brightness);

  // ---- 逐条执行 ----
  int ok = 0;   // 成功条数，作为返回值
  for (const auto & [id, value] : plan) {   // C++17 结构化绑定，直接解出 pair 的两项
    const int rc = set_ctrl(fd, id, value);
    if (rc != 0) {
      RCLCPP_WARN(
        rclcpp::get_logger("vision_cam"), "控件 0x%08x 写入 %d 失败：%s",
        id, value, rc == EINVAL ? "该模组不支持此控件" : std::strerror(rc));
      continue;   // 一条失败不影响其他条，继续下一条
    }
    // 写完后回读比对。有些驱动不返回错误，而是悄悄把值改到最近合法值，
    // 不回读就永远不知道实际生效的是多少。
    int32_t back = 0;
    if (get_ctrl(fd, id, &back) && back != value) {
      RCLCPP_WARN(
        rclcpp::get_logger("vision_cam"), "控件 0x%08x 被驱动截断：期望 %d 实际 %d",
        id, value, back);
    }
    ++ok;
  }
  ::close(fd);   // 关掉临时 fd。控件是设备级状态，关 fd 不会把它恢复成默认值。
  return ok;
}

}  // namespace vision_cam
