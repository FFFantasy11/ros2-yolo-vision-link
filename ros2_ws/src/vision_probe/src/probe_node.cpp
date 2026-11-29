// ============================================================================
// 链路探针：只统计，不推理、不显示。
// ============================================================================
//
// 【它回答一个问题】这条链路到底能跑多快、抖不抖、延迟多少。
//
// 它不参与业务，是个"尺子"。任何时候想知道链路好不好，跑它就够了。
//
// 【用法】
//   ros2 run vision_probe probe_node                          # 一直跑，Ctrl-C 看汇总
//   ros2 run vision_probe probe_node --ros-args -p seconds:=30.0    # 跑 30 秒自动汇总退出
//   ros2 run vision_probe probe_node --ros-args -p topic:=/image_raw/compressed
//
// 【它测的都是什么】
//   fps        每秒收到几帧
//   Mbps       带宽：字节数 * 8 / 秒 / 1e6
//   KB/帧      平均每帧大小（JPEG 质量、画面复杂度都会影响它）
//   帧间隔 p95 相邻两帧时间差的 95 分位 —— 衡量"抖不抖"，比平均值有用得多
//   延迟 p50   收到时刻 - 采集时刻 —— 真正用户能感知的那个数
//   卡顿次数   帧间隔 > 200ms 的次数 —— 一次卡顿比平均低 2fps 更影响观感
//
// 【为什么用分位数而不是平均值】
//   平均值会被极端值带偏。比如 19 帧都是 50ms、1 帧是 800ms，平均 87ms 看起来还行，
//   但 p95 会诚实地告诉你"有 5% 的帧等了 800ms"。实时系统看 p95/p99，不看均值。
//
// 【注意：延迟那一列含两台机器的时钟偏差】
//   两台都对过时（主机当 NTP、Pi 同步过来）误差 <1ms，可以直接信；
//   Pi 只连网线且网关留空时没有时间源，只能看相对变化。
//
// ============================================================================
#include <algorithm>   // std::nth_element：O(n) 求分位数，不用全排序
#include <chrono>      // steady_clock（测间隔）、system_clock（取墙钟时间算延迟）
#include <cstdio>      // printf / fflush
#include <deque>       // 滑动窗口容器，能从头删
#include <string>      // std::string(62, '=') 画分隔线
#include <vector>      // nth_element 需要随机访问容器

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>

namespace vision_probe
{

class ProbeNode : public rclcpp::Node
{
public:
  ProbeNode()
  : rclcpp::Node("vision_probe")
  {
    // seconds：0 表示一直跑，正数表示跑够这么多秒就自动汇总退出。
    // 自动化测试用后者，人肉观察用前者。
    topic_ = declare_parameter<std::string>("topic", "/image_raw/compressed");
    seconds_ = declare_parameter<double>("seconds", 0.0);

    // QoS 必须和发布端一致（BEST_EFFORT + depth 1），否则根本收不到消息。
    // 这是 ROS 2 最容易踩的坑：两端 QoS 不兼容时不报错，只是静默地没有数据。
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.best_effort();
    sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
      topic_, qos,
      // lambda 里只做一件事：把消息转给 on_msg。用 *msg 而不是 SharedPtr，
      // 是为了让 on_msg 的签名更简单（不需要关心所有权）。
      [this](sensor_msgs::msg::CompressedImage::SharedPtr msg) {on_msg(*msg);});

    t_win_ = std::chrono::steady_clock::now();   // 秒级统计窗口的起点
    printf("订阅 %s … Ctrl-C 结束\n\n", topic_.c_str());
  }

  double seconds() const {return seconds_;}

  // ==========================================================================
  // 每满 1 秒打印一行实时统计（主循环里反复调用，内部自己判断时间）
  // ==========================================================================
  void maybe_report(double elapsed)
  {
    const double dt = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - t_win_).count();
    if (dt < 1.0) {
      return;   // 不到 1 秒不打印，避免刷屏
    }
    // 这一秒内的平均值（窗口计数器在下面清零）
    const double fps = win_n_ / dt;
    const double mbps = win_bytes_ * 8.0 / dt / 1e6;          // 字节→比特→兆比特
    const double kb = win_n_ ? win_bytes_ / win_n_ / 1024.0 : 0.0;   // 防止除零
    // 分位数用的是全程滑窗（最多 2000 个样本），不是这一秒的 —— 太短的窗口算分位数没意义
    printf(
      "[%6.1fs] %5.1f fps | %6.1f Mbps | %6.1f KB/帧 | 间隔p95 %5.1f ms | "
      "延迟p50 %6.1f ms | 卡顿 %ld\n",
      elapsed, fps, mbps, kb, pct(gaps_, 0.95) * 1000.0, pct(lat_, 0.50) * 1000.0,
      static_cast<long>(stalls_));
    fflush(stdout);   // 强制刷出：否则重定向到文件时看不到实时输出（行缓冲）
    win_n_ = 0;
    win_bytes_ = 0;
    t_win_ = std::chrono::steady_clock::now();   // 重置窗口
  }

  // ==========================================================================
  // 结束时打印汇总
  // ==========================================================================
  void summary(double elapsed)
  {
    printf("\n%s\n", std::string(62, '=').c_str());   // 62 个等号的分隔线
    if (total_n_ == 0) {
      // 一帧都没有时，这段提示比"0 fps"有用得多，直接列出三个最常见的排查点
      printf("一帧都没收到。先确认：Pi 上 /image_raw/compressed 有发布者吗？\n");
      printf("  ros2 topic info /image_raw/compressed -v\n");
      printf("  两端 ROS_DOMAIN_ID 是否一致？网线是否通？FASTRTPS 配置是否一致？\n");
      return;
    }
    const double dur = std::max(elapsed, 1e-6);   // 防止极短运行时间导致除零
    printf("总帧数      %ld   用时 %.1fs\n", static_cast<long>(total_n_), dur);
    printf("平均帧率    %.1f fps\n", total_n_ / dur);
    printf("平均带宽    %.1f Mbps\n", total_bytes_ * 8.0 / dur / 1e6);
    printf("平均帧大小  %.1f KB\n", total_bytes_ / total_n_ / 1024.0);
    printf(
      "帧间隔      p50 %.1f / p95 %.1f / p99 %.1f ms\n",
      pct(gaps_, 0.50) * 1000.0, pct(gaps_, 0.95) * 1000.0, pct(gaps_, 0.99) * 1000.0);
    printf(
      "端到端延迟  p50 %.1f / p95 %.1f ms  (含两机时钟偏差)\n",
      pct(lat_, 0.50) * 1000.0, pct(lat_, 0.95) * 1000.0);
    printf("卡顿次数    %ld  (>200ms 的间隔)\n", static_cast<long>(stalls_));
    printf("%s\n", std::string(62, '=').c_str());
  }

private:
  // ==========================================================================
  // 每收到一帧调用一次 —— 全文件唯一的热路径，只做加法和入队
  // ==========================================================================
  void on_msg(const sensor_msgs::msg::CompressedImage & msg)
  {
    const auto now = std::chrono::steady_clock::now();   // 本地收到时刻（单调时钟）
    const double size = static_cast<double>(msg.data.size());

    // 帧间隔：只在有上一帧时才算（第一帧没有间隔可言）
    if (has_last_) {
      const double gap = std::chrono::duration<double>(now - last_t_).count();
      push(gaps_, gap);
      if (gap > 0.2) {   // 超过 200ms 记为一次卡顿：人的眼睛约 100ms 就能察觉停顿
        ++stalls_;
      }
    }
    last_t_ = now;
    has_last_ = true;

    // 两个计数器：total_* 全程累计（给汇总用），win_* 每秒清零（给实时打印用）
    ++total_n_;
    total_bytes_ += size;
    ++win_n_;
    win_bytes_ += size;

    // ---- 端到端延迟 ----
    // 用消息里带的采集时刻（Pi 的墙钟）和本机的墙钟相减。
    // 所以必须用 system_clock（真实时间）而不是 steady_clock（只保证单调）。
    // 两台机器时钟不同步时，这个差值会包含时钟偏差 —— 这是设计上的局限，注释里已说明。
    const double stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
    if (stamp > 0.0) {   // stamp 为 0 表示发布端没打时间戳，跳过这次统计
      const double now_s = std::chrono::duration<double>(
        std::chrono::system_clock::now().time_since_epoch()).count();
      push(lat_, now_s - stamp);
    }
  }

  /// 往滑窗里塞一个样本，超过 2000 个就丢最老的。
  /// 2000 个样本在 20fps 下覆盖 100 秒，足够算稳定的分位数，又不会吃内存。
  static void push(std::deque<double> & d, double v)
  {
    if (d.size() >= 2000) {
      d.pop_front();
    }
    d.push_back(v);
  }

  /// 求分位数 p（0~1）。用 nth_element 而不是完整排序：
  /// 只需要第 k 小的那一个数，O(n) 就够，全排序是 O(n log n)。
  static double pct(const std::deque<double> & d, double p)
  {
    if (d.empty()) {
      return 0.0;
    }
    std::vector<double> v(d.begin(), d.end());   // nth_element 需要随机访问迭代器，deque 不保证
    // 下标计算：p=0.95、size=100 时 k=95。min 防止 p=1.0 时越界。
    const std::size_t k = std::min(v.size() - 1,
        static_cast<std::size_t>(p * static_cast<double>(v.size())));
    std::nth_element(v.begin(), v.begin() + static_cast<long>(k), v.end());
    return v[k];   // 此时 v[k] 就是第 k 小的元素
  }

  // ---- 配置 ----
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr sub_;
  std::string topic_;
  double seconds_{0.0};

  // ---- 全程累计 ----
  long total_n_{0};
  double total_bytes_{0.0};
  long stalls_{0};
  std::deque<double> gaps_;   // 帧间隔样本
  std::deque<double> lat_;    // 延迟样本

  // ---- 当前秒窗口 ----
  long win_n_{0};
  double win_bytes_{0.0};
  std::chrono::steady_clock::time_point t_win_;

  // ---- 上一帧时刻（算间隔用）----
  std::chrono::steady_clock::time_point last_t_;
  bool has_last_{false};
};

}  // namespace vision_probe

// ============================================================================
// 入口：为什么用 SingleThreadedExecutor + spin_once 的循环，而不是 rclcpp::spin
//   rclcpp::spin(node) 会死循环处理回调，我们没机会在主线程里定时打印统计。
//   这里改成"手动 sping 一次 -> 检查要不要打印 -> 检查时间到没到"，
//   用一个线程同时完成收数据和输出。
// ============================================================================
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<vision_probe::ProbeNode>();
  rclcpp::executors::SingleThreadedExecutor ex;   // 单线程执行器：回调串行执行，无并发问题
  ex.add_node(node);

  const auto t0 = std::chrono::steady_clock::now();
  while (rclcpp::ok()) {
    // 最多阻塞 20ms 等一条消息。这个值要远小于帧间隔（50ms），
    // 否则检查秒窗口的粒度会变粗。
    ex.spin_once(std::chrono::milliseconds(20));
    const double elapsed =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    node->maybe_report(elapsed);
    if (node->seconds() > 0.0 && elapsed >= node->seconds()) {
      break;   // 指定了时长且已到点，退出循环去打印汇总
    }
  }
  const double elapsed =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  node->summary(elapsed);

  rclcpp::shutdown();
  return 0;
}
