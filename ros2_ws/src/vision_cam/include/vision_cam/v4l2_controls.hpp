// ============================================================================
// V4L2 控件直写（替代对 v4l2-ctl 命令行的 subprocess 调用）
// ============================================================================
//
// 【背景：为什么需要这个文件】
//
// Linux 摄像头有一堆可调参数（曝光、增益、亮度、白平衡…），这些参数通过
// V4L2 的 ioctl 接口暴露，每一类参数有一个 32 位的控件 ID（如 V4L2_CID_GAIN）。
// 系统自带的 v4l2-ctl 命令就是这些 ioctl 的包装。
//
// 我们为什么不用 v4l2-ctl：
//   1) 它是外部命令，每调一次要 fork+exec 一个进程，慢且依赖 v4l-utils 安装
//   2) 拿不到每个控件的真实写入结果（被驱动截断了也不知道）
//   3) 循环里反复调用会产生大量子进程
//
// 【为什么必须锁控件】
//   1) cv::VideoCapture::open() 会把所有控件恢复成驱动默认值，其中
//      exposure_dynamic_framerate 默认允许"动态降帧"。暗光下自动曝光把积分时间
//      拉到 100ms，帧率立刻从 20fps 掉到 10fps —— 这是阶段一踩过的坑。
//   2) 必须在 open 之后、开始取流之前下发，顺序也不能变：先允许手动曝光，
//      再写曝光时间，否则写进去的值会被自动曝光立刻覆盖。
//
// ============================================================================
#ifndef VISION_CAM__V4L2_CONTROLS_HPP_   // 头文件保护宏：防止同一文件被 include 两次
#define VISION_CAM__V4L2_CONTROLS_HPP_   // 命名习惯是 包名__文件名_HPP_

#include <string>   // std::string，设备路径

namespace vision_cam
{

/// 需要下发的控件集合。负值表示"该控件不改"，用于某些没有 gain 的模组。
///
/// 用结构体而不是一堆参数，好处是调用处可读：ctl.exposure = 100 一眼就知道在改什么，
/// 而且以后加新控件不需要改函数签名。
struct V4l2ControlSet
{
  bool dynamic_framerate_off{true};  ///< exposure_dynamic_framerate = 0，禁止自动降帧
  bool manual_exposure{true};        ///< auto_exposure = 1 (Manual Mode)，切到手动，否则曝光值写不进去
  int exposure{100};                 ///< exposure_time_absolute，单位 100µs，100 = 10ms
  int gain{63};                      ///< gain，0~63，越大越亮但噪点越多
  int brightness{0};                 ///< brightness，-128~127，0 是中性
};

/// 把控件逐个写到设备。
/// @param device  设备路径，如 "/dev/video0"
/// @param ctl     要写入的控件集合
/// @return 成功下发的控件个数；设备打不开时返回 -1。
///
/// 注意：返回值是"成功个数"而不是 0/1，因为某个模组可能没有 gain 控件（返回 EINVAL），
/// 那不算致命错误 —— 曝光能写进去就还能用，所以让调用方自己决定要不要警告。
int apply_controls(const std::string & device, const V4l2ControlSet & ctl);

}  // namespace vision_cam

#endif  // VISION_CAM__V4L2_CONTROLS_HPP_
