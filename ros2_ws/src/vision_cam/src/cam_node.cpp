// ============================================================================
// 树莓派端采集节点：V4L2 -> JPEG -> sensor_msgs/CompressedImage
// ============================================================================
//
// 【这个文件在整个系统里的位置】
//
//   USB 摄像头 ──► 【本节点】──► DDS 网线 ──► 主机 vision_detect ──► 浏览器
//                  采集+压缩                      推理
//
// 它只干一件事：把摄像头里的像素拿出来，压成 JPEG，发到话题上。
// 它不认识画面里是什么（那是 YOLO 的活），也不管谁在收（ROS 话题是广播）。
//
// 【代码结构（从上往下读三遍就懂了）】
//
//   CamNode::CamNode()    构造函数：读参数、建发布者（不碰硬件）
//   CamNode::open_camera()  打开设备、设格式、锁曝光（一次性，失败就退出）
//   CamNode::run()          主循环：读一帧 -> 压 JPEG -> 发出去，无限重复
//   main()                  把上面三步串起来
//
// ----------------------------------------------------------------------------
// 【设计要点：每一条都是实测换来的，改动前请先读注释】
//
//   1) 只发压缩图，QoS 用 BEST_EFFORT + KEEP_LAST(1)。
//      旧方案 usb_cam 用 RELIABLE + depth 100，640x480 YUYV 一帧 600KB，
//      100 帧历史 = 61MB，下游一慢就积压，端到端延迟从 950ms 涨到 1177ms。
//      宁可丢帧也绝不排队，这是实时视频唯一正确的取舍。
//
//   2) --buffers 必须 > 1：单缓冲下驱动要等缓冲区回收才能重新入队，
//      实测 1 -> 10.1fps，4 -> 19.9fps，8 -> 19.9fps，取 4 兼顾延迟。
//
//   3) FOURCC 必须在宽高之前设，否则驱动可能锁到别的格式上。
//
//   4) 打开设备会把控件恢复成默认值，必须在 open 之后重新锁死（见 v4l2_controls.hpp）。
//
//   5) 这个模组 MJPG 上限只有 10fps，YUYV 才能到 20fps，所以默认 YUYV。
//
// ============================================================================

// ---------- 标准库 ----------
#include <chrono>    // std::chrono::steady_clock：单调时钟，用来算 fps，不受系统改时间影响
#include <cstdio>    // printf 家族（本文件其实没直接用，留着供调试）
#include <memory>    // std::make_shared，创建节点的智能指针
#include <string>    // std::string，参数都是字符串
#include <vector>    // std::vector<uchar>：JPEG 编码结果的缓冲区

// ---------- OpenCV：只用到三个模块，不是全家桶 ----------
#include <opencv2/core.hpp>       // cv::Mat：图像的内存表示（宽、高、通道、数据指针）
#include <opencv2/imgcodecs.hpp>  // cv::imencode / cv::IMWRITE_JPEG_QUALITY：JPEG 编码
#include <opencv2/videoio.hpp>    // cv::VideoCapture：打开摄像头、读帧、设参数

// ---------- ROS 2 ----------
#include <rclcpp/rclcpp.hpp>                          // 节点基类、日志、参数、QoS
#include <sensor_msgs/msg/compressed_image.hpp>       // 消息类型：一帧压好的图 + header

// ---------- 本包内的 V4L2 控件写入 ----------
#include "vision_cam/v4l2_controls.hpp"  // apply_controls()：直接写曝光/增益（绕开 VideoCapture）

namespace vision_cam
{

// ============================================================================
// CamNode：一个 ROS 2 节点 = 一个有名字的进程，能读写参数、收发消息
// 继承 rclcpp::Node 是 ROS 2 的固定写法，基类负责 DDS 通信、参数服务器等
// ============================================================================
class CamNode : public rclcpp::Node
{
public:
  // 构造函数：只做"配置"，不碰硬件。
  // 好处是即使摄像头坏了，节点也能正常构造出来并打印清晰的错误，而不是直接崩。
  CamNode()
  : rclcpp::Node("vision_cam")   // 节点名，命令行里 ros2 node list 看到的就是这个
  {
    // ---- 读参数 ----
    // declare_parameter<类型>("名字", 默认值)：声明 + 取默认值。
    // 用户可以通过 yaml 文件或 --ros-args -p 名字:=值 覆盖。
    // 这些默认值和 config/cam.yaml 里的一致性要保持（改一处就要改另一处）。
    device_ = declare_parameter<std::string>("device", "/dev/video0");
    topic_ = declare_parameter<std::string>("topic", "/image_raw/compressed");
    width_ = declare_parameter<int>("width", 640);        // 分辨率宽度
    height_ = declare_parameter<int>("height", 480);     // 分辨率高度
    fps_ = declare_parameter<double>("fps", 20.0);       // 期望帧率（驱动可能不照做）
    fourcc_ = declare_parameter<std::string>("fourcc", "YUYV");  // 像素格式，见文件头第 5 条
    quality_ = declare_parameter<int>("quality", 80);    // JPEG 质量 0~100，越大越清晰也越大
    frame_id_ = declare_parameter<std::string>("frame_id", "camera_optical_frame");  // 坐标系名
    buffers_ = declare_parameter<int>("buffers", 4);     // 驱动缓冲数，见文件头第 2 条
    print_every_ = declare_parameter<int>("print_every", 40);  // 每 N 帧打一行日志，0=不打
    lock_controls_ = declare_parameter<bool>("lock_controls", true);  // 是否锁定曝光等控件
    exposure_ = declare_parameter<int>("exposure", 100);      // 曝光时间，单位 100µs（100 = 10ms）
    gain_ = declare_parameter<int>("gain", 63);               // 增益，0~63
    brightness_ = declare_parameter<int>("brightness", 0);    // 亮度，-128~127

    // ---- 建发布者 ----
    // rclcpp::QoS 是"服务质量"，决定丢了怎么办、缓存几帧。
    // KeepLast(1)：队列只留最新 1 帧，旧的直接扔。
    // best_effort()：允许底层丢包，不重传 —— 视频就是这样，晚到的帧没有价值。
    //
    // 这一行决定了整个链路的性格：不会积压，只会掉帧。
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.best_effort();
    pub_ = create_publisher<sensor_msgs::msg::CompressedImage>(topic_, qos);
  }

  // ==========================================================================
  // 打开摄像头并设好一切。返回 false 表示打不开，main() 会直接退出。
  // 只在启动时调用一次，运行中不会重来。
  // ==========================================================================
  bool open_camera()
  {
    // FOURCC 是 4 个字符的格式标识（"YUYV"、"MJPG"），少于/多于 4 个喂给
    // cv::VideoWriter::fourcc() 会得到垃圾值，所以先拦一道。
    if (fourcc_.size() != 4) {
      RCLCPP_ERROR(get_logger(), "fourcc 必须是 4 个字符，收到 \"%s\"", fourcc_.c_str());
      return false;
    }

    // CAP_V4L2 强制走 Linux 的 V4L2 后端（而不是 GStreamer 或 FFmpeg）。
    // 只有 V4L2 才认 DEVICE 路径 + 我们需要的那几个 CAP_PROP_* 参数。
    cap_.open(device_, cv::CAP_V4L2);
    if (!cap_.isOpened()) {
      RCLCPP_ERROR(get_logger(), "打不开摄像头 %s", device_.c_str());
      // 打不开的常见原因：设备号不对（试试 /dev/video1）、被别的进程占着
      // （比如 systemd 的 vision-cam 已经在跑）、权限不足（要加入 video 组）
      return false;
    }

    // 顺序不可调换：FOURCC -> 宽 -> 高 -> fps -> 缓冲数
    // 原因：某些驱动一旦按某个格式协商成功，再改宽高会被拒绝或自动换格式。
    // 先把"用什么格式"定下来，再谈尺寸。
    cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc(
        fourcc_[0], fourcc_[1], fourcc_[2], fourcc_[3]));  // 4 个字符拆成 4 个 char
    cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    cap_.set(cv::CAP_PROP_FPS, fps_);
    cap_.set(cv::CAP_PROP_BUFFERSIZE, buffers_);  // 驱动内部缓冲帧数，1 会掉一半帧率

    // 驱动会给出它实际接受的格式，不以参数为准，以回读为准。
    // 有些摄像头不支持 640x480@20，会悄悄给你 640x480@30 或 800x600。
    const int w = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_WIDTH));
    const int h = static_cast<int>(cap_.get(cv::CAP_PROP_FRAME_HEIGHT));
    const double real_fps = cap_.get(cv::CAP_PROP_FPS);

    // ---- 锁控件 ----
    // 为什么必须做：open() 会把所有 V4L2 控件恢复成驱动默认值，而默认值里
    // exposure_auto 是"自动"、exposure_auto_priority 是 1（允许动态降帧）。
    // 暗光下自动曝光会把积分时间拉到 100ms，帧率立刻从 20fps 掉到 10fps。
    // 这里绕开 OpenCV，用 ioctl 直接写（见 v4l2_controls.cpp），写不进去会明确报警。
    if (lock_controls_) {
      V4l2ControlSet ctl;
      ctl.exposure = exposure_;
      ctl.gain = gain_;
      ctl.brightness = brightness_;
      const int n = apply_controls(device_, ctl);   // 返回成功写入的控件个数，-1 表示设备打不开
      RCLCPP_INFO(get_logger(), "已下发 %d 个控件（曝光 %d x100µs、增益 %d）", n, exposure_, gain_);
      if (n < 0) {
        // 注意：n<0 时前面那行 INFO 已经打印了负数，看起来有点怪，
        // 但保留它是为了在日志里同时看到"尝试过"和"失败了"。
        RCLCPP_WARN(get_logger(), "控件未下发，暗光下可能自动降帧到 10fps");
      }
    }

    // 把真实协商结果打出来，方便对照 v4l2-ctl --list-formats-ext 排查
    RCLCPP_INFO(
      get_logger(), "%s %s %dx%d @%.1ffps -> %s (q%d, buffers %d)", device_.c_str(),
      fourcc_.c_str(), w, h, real_fps, topic_.c_str(), quality_, buffers_);
    if (w != width_ || h != height_) {
      RCLCPP_WARN(
        get_logger(), "驱动实际分辨率 %dx%d 与请求 %dx%d 不一致", w, h, width_, height_);
    }
    return true;
  }

  /// 主循环：阻塞在 cap_.read() 上，由摄像头节奏驱动，不做额外 sleep。
  void run()
  {
    // 复用同一个缓冲区，避免每帧都重新分配内存（20fps 下差别很明显）。
    // reserve 预分配 64KB：实测一帧 JPEG 约 37~57KB，够用且不浪费。
    std::vector<uchar> buf;
    buf.reserve(64 * 1024);

    // JPEG 质量参数，格式是 {参数ID, 值} 成对出现，一次可以传多个
    const std::vector<int> jpeg_params{cv::IMWRITE_JPEG_QUALITY, quality_};

    int64_t n = 0;      // 累计成功发出的帧数
    int64_t fail = 0;   // 累计取帧失败次数
    auto t0 = std::chrono::steady_clock::now();   // 用于算平均帧率的起点

    // rclcpp::ok() 在收到 Ctrl-C / SIGTERM 时变 false，循环自然退出
    while (rclcpp::ok()) {
      cv::Mat frame;   // 每轮新建一个 Mat 头（只是几字节的元信息，像素数据由驱动填充）

      // read() 是阻塞的：没有新帧就卡在这里等。
      // 这正是"由摄像头节奏驱动"的含义 —— 不需要 sleep(1/fps)，
      // 摄像头给多快就发多快，也不会有定时器带来的节拍抖动。
      if (!cap_.read(frame) || frame.empty()) {
        // 失败很常见（USB 偶发丢包），不必每次都刷屏：
        // 只在第 1、101、201… 次打印
        if (++fail % 100 == 1) {
          RCLCPP_WARN(get_logger(), "取帧失败（累计 %ld 次）", static_cast<long>(fail));
        }
        continue;   // 直接下一轮，不退出
      }

      // 把 BGR 像素压成 JPEG，结果写进 buf（会先清空再填）
      // 参数：扩展名决定编码器、目标缓冲区、质量参数
      if (!cv::imencode(".jpg", frame, buf, jpeg_params)) {
        RCLCPP_WARN(get_logger(), "JPEG 编码失败");
        continue;
      }

      // ---- 组装并发送消息 ----
      sensor_msgs::msg::CompressedImage msg;
      msg.header.stamp = now();                              // 采集时刻（两台机器对过时后才有意义）
      msg.header.frame_id = frame_id_;                       // 坐标系名，本链路不用于 TF，仅占位
      msg.format = "jpeg";                                   // 声明压缩格式，接收方据此选解码器
      msg.data.assign(buf.begin(), buf.end());               // 深拷贝 JPEG 字节到消息里
      pub_->publish(msg);                                    // 交给 DDS，谁订阅谁收（0 个订阅者也不报错）

      ++n;
      // 每 print_every_ 帧打一行统计。elapsed 从 t0 开始累加，所以 n/dt 是
      // "从启动到现在的平均帧率"，不是瞬时值 —— 更稳，也更能反映真实水平。
      if (print_every_ > 0 && n % print_every_ == 0) {
        const double dt =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        RCLCPP_INFO(
          get_logger(), "%ld 帧 | %5.1f fps | %5.1f KB/帧", static_cast<long>(n),
          n / dt, buf.size() / 1024.0);
      }
    }
  }

private:
  // ---- 硬件与通信对象 ----
  cv::VideoCapture cap_;   // 摄像头句柄（持有 /dev/video0 的 fd 和驱动缓冲）
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_;  // 发布者

  // ---- 参数副本 ----
  // 每个成员都对应一个 ROS 参数。写成成员是为了在 open_camera()/run() 里直接取用，
  // 避免反复调 get_parameter()（每次都带锁，热路径上不划算）。
  std::string device_;
  std::string topic_;
  std::string fourcc_;
  std::string frame_id_;
  int width_{640};
  int height_{480};
  int quality_{80};
  int buffers_{4};
  int print_every_{40};
  int exposure_{100};
  int gain_{63};
  int brightness_{0};
  double fps_{20.0};
  bool lock_controls_{true};
};

}  // namespace vision_cam

// ============================================================================
// 入口：标准 ROS 2 程序的四步
//   1. rclcpp::init        初始化 DDS、解析命令行
//   2. 创建节点            读参数、建发布者
//   3. 干活                本程序是阻塞式主循环，不是 executor 回调模型
//   4. rclcpp::shutdown    释放资源
// ============================================================================
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<vision_cam::CamNode>();

  // 打不开摄像头就没必要继续，直接以非 0 退出码结束。
  // systemd 看到非 0 退出会按 Restart=always 重试，所以枚举慢的情况能自愈。
  if (!node->open_camera()) {
    rclcpp::shutdown();
    return 1;
  }
  node->run();   // 正常情况下永远不返回，直到收到 Ctrl-C

  rclcpp::shutdown();
  return 0;
}
