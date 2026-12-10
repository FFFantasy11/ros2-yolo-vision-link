// ============================================================================
// imu_node.cpp — 树莓派端 MPU6050 采集节点
// ============================================================================
//
// 职责一句话：每 10 ms 通过 I2C 读一次 MPU6050 的 14 字节原始数据，
// 换算成 SI 单位后发布 sensor_msgs/Imu。
//
// ── 为什么姿态解算不在这里做 ─────────────────────────────────────────────
// 本节点只发"原始测量"（加速度 m/s²、角速度 rad/s），orientation 留空并
// 置 covariance[0]=-1 表示"本节点不提供姿态"。原因有三：
//   1. 滤波参数（beta/gain）需要现场对着实际运动调，放在主机上改参数
//      不必重启树莓派，也不必重新编译；
//   2. 树莓派端因此零第三方依赖——不需要 Eigen、不需要 Madgwick 实现；
//   3. 将来换 IMU 型号（比如 9 轴的 ICM20948），本文件一行都不用改。
// 姿态由主机端 imu_filter_madgwick 融合，详见 scripts/host/start_imu_fusion.sh。
//
// ── 为什么直接 ioctl 而不是用内核 iio 驱动 ────────────────────────────────
// Raspberry Pi 的固件里没有现成的 mpu6050 overlay，要用内核 inv-mpu6050
// 得自己写 dts 再编译；而且该驱动对克隆芯片的 WHO_AM_I 匹配并不稳。
// 用户态读寄存器总共不到 200 行，时序完全可控，出问题也容易定位。
//
// ── 线程模型 ─────────────────────────────────────────────────────────────
// 单线程 executor + 一个 10 ms 定时器。回调里只做"I2C 读 + 消息发布"，
// 全程 <1 ms，不会阻塞 executor。真正的抖动来源是 CPU 调度，不是这里。
// ============================================================================

#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>   // std::max({})：校准取三轴标准差的最大值
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>      // std::snprintf：把地址格式化成 "68"
#include <cstring>
#include <initializer_list>
#include <stdexcept>
#include <string>
#include <thread>      // std::this_thread::sleep_for：校准期间的节拍
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace vision_imu
{

// ============================================================================
// MPU6050 寄存器地址
// ============================================================================
// 这些都是芯片手册（RM-MPU-6000A-00）里的固定值，不是可配置项。
// 只列出本文件用到的几个，完整寄存器表有 100 多个。
constexpr uint8_t REG_SMPLRT_DIV   = 0x19;  // 采样率分频
constexpr uint8_t REG_CONFIG       = 0x1A;  // 数字低通滤波 DLPF
constexpr uint8_t REG_GYRO_CONFIG  = 0x1B;  // 陀螺量程
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;  // 加速度量程
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;  // 数据区起点，从这开始连续读 14 字节
constexpr uint8_t REG_PWR_MGMT_1   = 0x6B;  // 电源管理与时钟源
constexpr uint8_t REG_WHO_AM_I     = 0x75;  // 芯片 ID，用来确认通信是否真的通

/// 重力加速度。MPU6050 输出的是"以 g 为单位"的加速度，要换成 m/s²
constexpr double GRAVITY = 9.80665;
/// 角度转弧度的系数。陀螺输出 °/s，而 sensor_msgs/Imu 要求 rad/s
constexpr double DEG2RAD = 3.14159265358979323846 / 180.0;

// ============================================================================
// 一次读数对应的 7 个原始值（大端有符号 16 位）
// ============================================================================
struct RawSample
{
  int16_t ax, ay, az;   // 加速度原始值，单位 LSB
  int16_t temp;         // 内部温度原始值，换算公式见 temperature()
  int16_t gx, gy, gz;   // 角速度原始值，单位 LSB
};

// ============================================================================
// 节点
// ============================================================================
class ImuNode : public rclcpp::Node
{
public:
  ImuNode()
  : Node("vision_imu")
  {
    // ---- 读参数 ----
    // 每一项都与 config/imu.yaml 对应；yaml 没写的用这里的默认值。
    // 默认值特意和 yaml 保持一致，这样"只跑二进制不带参数文件"也能工作。
    device_         = declare_parameter<std::string>("device", "/dev/i2c-1");
    address_        = declare_parameter<int>("address", 0x68);
    topic_          = declare_parameter<std::string>("topic", "/imu/data_raw");
    frame_id_       = declare_parameter<std::string>("frame_id", "imu_link");
    rate_hz_        = declare_parameter<double>("rate_hz", 100.0);
    gyro_range_dps_ = declare_parameter<int>("gyro_range_dps", 500);
    accel_range_g_  = declare_parameter<int>("accel_range_g", 2);
    dlpf_           = declare_parameter<int>("dlpf", 3);
    calibrate_      = declare_parameter<bool>("calibrate", true);
    calib_samples_  = declare_parameter<int>("calib_samples", 200);
    calib_max_std_  = declare_parameter<double>("calib_max_std", 200.0);
    print_every_    = declare_parameter<int>("print_every", 500);

    // ---- 参数合法性检查 ----
    // 这些值喂错不会立刻崩，而是变成"数据看起来正常但全错"，所以宁可启动就拒绝。
    if (rate_hz_ <= 0.0 || rate_hz_ > 1000.0) {
      throw std::runtime_error("rate_hz 必须在 (0, 1000] 之间");
    }
    if (calib_samples_ < 1) {
      throw std::runtime_error("calib_samples 必须 >= 1");
    }

    // 量程 → 档位索引。MPU6050 用 2 位表示档位，索引同时决定换算系数。
    gyro_idx_  = range_index(gyro_range_dps_, {250, 500, 1000, 2000}, "gyro_range_dps");
    accel_idx_ = range_index(accel_range_g_, {2, 4, 8, 16}, "accel_range_g");

    // LSB 换算系数：raw / sens = 物理量
    //   陀螺：131 / 65.5 / 32.8 / 16.4  [LSB per °/s]
    //   加速度：16384 / 8192 / 4096 / 2048  [LSB per g]
    static constexpr double GYRO_SENS[4]  = {131.0, 65.5, 32.8, 16.4};
    static constexpr double ACCEL_SENS[4] = {16384.0, 8192.0, 4096.0, 2048.0};
    gyro_sens_  = GYRO_SENS[gyro_idx_];
    accel_sens_ = ACCEL_SENS[accel_idx_];

    // ---- 打开设备并配置芯片 ----
    open_device();
    init_chip();

    // ---- 零偏校准 ----
    // calibrate_ 为 false 时跳过，零偏保持 0：适合"设备一上电就在动"的场景，
    // 但代价是陀螺积分会持续漂移，必须由使用方知道这一点。
    if (calibrate_) {
      calibrate_gyro_bias();
    } else {
      RCLCPP_WARN(
        get_logger(),
        "已跳过零偏校准：陀螺积分会持续漂移（典型 1~5°/分钟），"
        "静止启动时建议把 calibrate 设为 true");
    }

    // ---- 发布者 ----
    // 与 cam_node 同样选 BEST_EFFORT + KEEP_LAST(1)：
    //   IMU 是实时传感器数据，晚到的样本没有价值，宁可丢也不要排队。
    //   一帧 100Hz 数据只有几百字节，本来也不会积压，但语义上应保持一致。
    //   注意：下游用 ros2 topic echo/hz 时必须加 --qos-reliability best_effort，
    //   否则默认的 RELIABLE 订阅连不上（不报错，只是静默收不到）。
    rclcpp::QoS qos(rclcpp::KeepLast(1));
    qos.best_effort();
    pub_ = create_publisher<sensor_msgs::msg::Imu>(topic_, qos);

    // ---- 定时器 ----
    // 周期由 rate_hz 决定（100Hz → 10ms）。这才是真正的"采样节拍"。
    // 注意 MPU6050 内部也在按同样的频率采样（SMPLRT_DIV 已设置），
    // 所以每次读到的都是"最新的一个样本"，不会重复读同一个值。
    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&ImuNode::on_timer, this));

    t_start_ = std::chrono::steady_clock::now();
    t_last_  = t_start_;

    RCLCPP_INFO(
      get_logger(), "%s 已就绪：0x%02X，±%d°/s、±%dg、DLPF=%d，%.1f Hz -> %s",
      device_.c_str(), address_, gyro_range_dps_, accel_range_g_, dlpf_,
      rate_hz_, topic_.c_str());
  }

  ~ImuNode() override
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

private:
  // ==========================================================================
  // 参数辅助
  // ==========================================================================

  /// 把"物理量程"映射成 0~3 的档位索引，非法值直接抛异常
  static int range_index(int value, std::initializer_list<int> allowed, const char* name)
  {
    int i = 0;
    for (int v : allowed) {
      if (v == value) {
        return i;
      }
      ++i;
    }
    throw std::runtime_error(
            std::string(name) + " 取值必须是 250/500/1000/2000 或 2/4/8/16 之一，收到 " +
            std::to_string(value));
  }

  // ==========================================================================
  // I2C 底层
  // ==========================================================================

  void open_device()
  {
    // O_RDWR：既要读数据区，也要写配置寄存器
    fd_ = ::open(device_.c_str(), O_RDWR);
    if (fd_ < 0) {
      // 最常见的三个原因，直接写进日志省得再查：
      //   1. 设备节点不存在 —— i2cdetect -l 看看有没有 i2c-1
      //   2. 权限不足 —— 用户不在 i2c 组（i2c-tools 的 udev 规则把组设成了 i2c）
      //   3. 内核没加载 i2c-dev 模块
      throw std::runtime_error(
              "打不开 " + device_ + "：" + std::strerror(errno) +
              "（检查 i2cdetect -l、以及当前用户是否在 i2c 组）");
    }

    // I2C_SLAVE 告诉内核"接下来 write/read 默认发给这个地址"。
    // 这一步不做，后面 write_reg 会报 EINVAL。
    if (::ioctl(fd_, I2C_SLAVE, address_) < 0) {
      const std::string msg =
        "设置从机地址 0x" + to_hex(address_) + " 失败：" + std::strerror(errno);
      ::close(fd_);
      fd_ = -1;
      throw std::runtime_error(msg);
    }
  }

  /// 从 reg 开始连续读 n 字节。
  /// 用 I2C_RDWR 把"写地址"和"读数据"合成一次原子操作，
  /// 避免两次独立 syscall 之间被别的进程插进来操作同一总线。
  bool read_regs(uint8_t reg, uint8_t* buf, size_t n)
  {
    uint8_t reg_addr = reg;

    struct i2c_msg msgs[2];
    std::memset(msgs, 0, sizeof(msgs));

    // 第一段：把寄存器地址写出去（flags=0 表示写）
    msgs[0].addr  = static_cast<uint16_t>(address_);
    msgs[0].flags = 0;
    msgs[0].len   = 1;
    msgs[0].buf   = &reg_addr;

    // 第二段：读取 n 字节（I2C_M_RD 表示读）。
    // MPU6050 在连续读时会自动递增寄存器地址，所以从 0x3B 一次读 14 字节即可。
    msgs[1].addr  = static_cast<uint16_t>(address_);
    msgs[1].flags = I2C_M_RD;
    msgs[1].len   = static_cast<uint16_t>(n);
    msgs[1].buf   = buf;

    struct i2c_rdwr_ioctl_data xfer;
    xfer.msgs  = msgs;
    xfer.nmsgs = 2;

    // 成功时返回处理的消息数（2），失败返回 -1
    return ::ioctl(fd_, I2C_RDWR, &xfer) == 2;
  }

  /// 写单个寄存器。地址已由 I2C_SLAVE 设好，所以直接 write 两个字节。
  bool write_reg(uint8_t reg, uint8_t val)
  {
    uint8_t b[2] = {reg, val};
    return ::write(fd_, b, 2) == 2;
  }

  // ==========================================================================
  // 芯片初始化
  // ==========================================================================

  void init_chip()
  {
    // ---- 0. 先确认通信真的通 ----
    // WHO_AM_I 是只读寄存器，固定返回 0x68（部分克隆片返回 0x72/0x98）。
    // 读不到或者值不对，说明接线/地址有问题，后面所有配置都会静默失败。
    uint8_t who = 0;
    if (!read_regs(REG_WHO_AM_I, &who, 1)) {
      throw std::runtime_error(
              "读 WHO_AM_I 失败（I2C 无应答）。检查 SDA/SCL 是否接反、"
              "模块是否供电、AD0 是否接地（对应地址 0x68）");
    }
    if (who != 0x68 && who != 0x72 && who != 0x98) {
      RCLCPP_WARN(
        get_logger(), "WHO_AM_I 读到 0x%02X，不是常见的 0x68（可能是兼容芯片）", who);
    } else {
      RCLCPP_INFO(get_logger(), "WHO_AM_I = 0x%02X，通信正常", who);
    }

    // ---- 1. 复位 ----
    // bit7 = DEVICE_RESET。复位后芯片进入 sleep，所有寄存器回默认值。
    // 必须等 100ms：手册要求复位时间 100ms，等短了后续写入可能被忽略。
    write_reg(REG_PWR_MGMT_1, 0x80);
    ::usleep(100000);

    // ---- 2. 唤醒并选时钟源 ----
    // 0x01 = CLKSEL 选 PLL with X axis gyroscope reference。
    // 为什么不用内部 8MHz RC（0x00）：RC 振荡器随温度漂，会直接体现在
    // 采样率上；用陀螺 PLL 更稳。代价是陀螺必须上电，但这本来就是必须的。
    write_reg(REG_PWR_MGMT_1, 0x01);
    ::usleep(10000);

    // ---- 3. 采样率分频 ----
    // 开了 DLPF 后，内部采样率固定 1kHz，输出率 = 1000 / (1 + div)。
    // 100Hz → div = 9。注意上限是 1000Hz（div=0）。
    auto div = static_cast<int>(1000.0 / rate_hz_ + 0.5) - 1;
    if (div < 0) {
      div = 0;
    }
    if (div > 255) {
      div = 255;
    }
    write_reg(REG_SMPLRT_DIV, static_cast<uint8_t>(div));

    // ---- 4. 数字低通滤波 ----
    // 这是"硬件抗混叠"。100Hz 采样时 Nyquist 是 50Hz，DLPF 选 44Hz（档位 3）
    // 正好在其下，能把电机/云台的高频振动先滤掉，否则会混叠进姿态。
    write_reg(REG_CONFIG, static_cast<uint8_t>(dlpf_ & 0x07));

    // ---- 5/6. 量程 ----
    // 档位写在 bit4:3（<<3），低 3 位是自检位，保持 0。
    write_reg(REG_GYRO_CONFIG, static_cast<uint8_t>(gyro_idx_ << 3));
    write_reg(REG_ACCEL_CONFIG, static_cast<uint8_t>(accel_idx_ << 3));

    // ---- 7. 让滤波器稳定 ----
    // 改完 DLPF 后内部滤波器需要几个采样周期才收敛，等 20ms 再开始读，
    // 否则前几个样本会带着复位瞬间的跳变，污染零偏校准。
    ::usleep(20000);
  }

  // ==========================================================================
  // 读数
  // ==========================================================================

  bool read_sample(RawSample& s)
  {
    // 从 ACCEL_XOUT_H(0x3B) 连续读 14 字节：
    //   [0..1] AX  [2..3] AY  [4..5] AZ
    //   [6..7] TEMP
    //   [8..9] GX  [10..11] GY  [12..13] GZ
    uint8_t b[14];
    if (!read_regs(REG_ACCEL_XOUT_H, b, sizeof(b))) {
      return false;
    }

    s.ax   = be16(b + 0);
    s.ay   = be16(b + 2);
    s.az   = be16(b + 4);
    s.temp = be16(b + 6);
    s.gx   = be16(b + 8);
    s.gy   = be16(b + 10);
    s.gz   = be16(b + 12);
    return true;
  }

  /// 大端有符号 16 位转 int16。
  /// 先拼成 uint16 再转有符号，避免 (p[0]<<8 | p[1]) 直接截断时
  /// 负数变成大正数（-1 的补码是 0xFFFF，直接赋给 int16 才是对的）。
  static int16_t be16(const uint8_t* p)
  {
    return static_cast<int16_t>(static_cast<uint16_t>((p[0] << 8) | p[1]));
  }

  /// 内部温度换算：T(°C) = raw / 340 + 36.53
  static double temperature(int16_t raw)
  {
    return static_cast<double>(raw) / 340.0 + 36.53;
  }

  // ==========================================================================
  // 零偏校准
  // ==========================================================================
  void calibrate_gyro_bias()
  {
    RCLCPP_INFO(
      get_logger(), "开始零偏校准：请保持设备静止 %.1f 秒（%d 个样本）",
      calib_samples_ / rate_hz_, calib_samples_);

    std::vector<double> gx, gy, gz;
    gx.reserve(calib_samples_);
    gy.reserve(calib_samples_);
    gz.reserve(calib_samples_);

    double sum_ax = 0, sum_ay = 0, sum_az = 0;
    int got = 0;

    // 校准期间直接按 1/rate 睡眠，不经过 executor——此时定时器还没启动，
    // 也不该在 spin 之前依赖回调。
    const auto period = std::chrono::duration<double>(1.0 / rate_hz_);

    while (got < calib_samples_ && rclcpp::ok()) {
      RawSample s;
      if (read_sample(s)) {
        gx.push_back(s.gx);
        gy.push_back(s.gy);
        gz.push_back(s.gz);
        sum_ax += s.ax;
        sum_ay += s.ay;
        sum_az += s.az;
        ++got;
      }
      std::this_thread::sleep_for(period);
    }

    if (got == 0) {
      throw std::runtime_error("零偏校准期间一个样本都没读到，I2C 可能不稳定");
    }

    bias_gx_ = mean(gx);
    bias_gy_ = mean(gy);
    bias_gz_ = mean(gz);

    // 标准差用来判断"到底静止了没有"。在动的时候取均值没有意义，
    // 但也不该直接失败——给出警告，让使用者自己决定是否重来。
    const double sd = std::max({std_dev(gx, bias_gx_), std_dev(gy, bias_gy_), std_dev(gz, bias_gz_)});
    if (sd > calib_max_std_) {
      RCLCPP_WARN(
        get_logger(),
        "校准期间抖动偏大（σ=%.1f LSB > %.1f），零偏可能不准，建议重新静止校准",
        sd, calib_max_std_);
    }

    // 加速度的零偏严格来说不能这样扣：加速度计测的是"重力 + 运动加速度"，
    // 静止时的读数取决于安装姿态（水平放置时 Z 轴约 +16384，而不是 0）。
    // 所以这里只记录均值用于诊断，不做扣除——扣了反而会把真实重力扣掉。
    // 需要精确的加速度零偏，应在已知水平的台面上按轴单独标定。
    const double ax_g = (sum_ax / got) / accel_sens_;
    const double ay_g = (sum_ay / got) / accel_sens_;
    const double az_g = (sum_az / got) / accel_sens_;
    const double norm = std::sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g);

    RCLCPP_INFO(
      get_logger(), "零偏(陀螺) x=%.1f y=%.1f z=%.1f LSB，σ=%.1f；"
      "加速度均值 %.2f/%.2f/%.2f g，模长 %.3f g",
      bias_gx_, bias_gy_, bias_gz_, sd, ax_g, ay_g, az_g, norm);

    // 模长偏离 1g 说明校准时机身不水平（或正在加速）。
    // 这会影响后面姿态的初始 roll/pitch，值得提示一句。
    if (std::abs(norm - 1.0) > 0.05) {
      RCLCPP_WARN(
        get_logger(), "加速度模长偏离 1g 达 %.1f%%，若这不是预期姿态，"
        "请把设备放平后重新校准", std::abs(norm - 1.0) * 100.0);
    }
  }

  static double mean(const std::vector<double>& v)
  {
    if (v.empty()) {
      return 0.0;
    }
    double s = 0.0;
    for (double x : v) {
      s += x;
    }
    return s / static_cast<double>(v.size());
  }

  static double std_dev(const std::vector<double>& v, double m)
  {
    if (v.size() < 2) {
      return 0.0;
    }
    double s = 0.0;
    for (double x : v) {
      s += (x - m) * (x - m);
    }
    return std::sqrt(s / static_cast<double>(v.size() - 1));
  }

  // ==========================================================================
  // 定时器回调：这才是正式的数据通路
  // ==========================================================================
  void on_timer()
  {
    RawSample s;
    if (!read_sample(s)) {
      // I2C 偶发失败（总线被拉低、接触不良）很常见，不必刷屏。
      // 只在第 1、101、201… 次打印，其余静默计数。
      if (++fail_ % 100 == 1) {
        RCLCPP_WARN(get_logger(), "I2C 读失败（累计 %ld 次）", static_cast<long>(fail_));
      }
      return;
    }

    // ---- 组装消息 ----
    sensor_msgs::msg::Imu msg;
    msg.header.stamp    = now();       // 与 cam_node 同源（ROS 时间），两端对时后可直接比较
    msg.header.frame_id = frame_id_;

    // 角速度：扣零偏 → 除以灵敏度 → °/s 转 rad/s
    msg.angular_velocity.x = (s.gx - bias_gx_) / gyro_sens_ * DEG2RAD;
    msg.angular_velocity.y = (s.gy - bias_gy_) / gyro_sens_ * DEG2RAD;
    msg.angular_velocity.z = (s.gz - bias_gz_) / gyro_sens_ * DEG2RAD;

    // 加速度：LSB → g → m/s²。不扣零偏（见 calibrate_gyro_bias 里的说明）
    msg.linear_acceleration.x = s.ax / accel_sens_ * GRAVITY;
    msg.linear_acceleration.y = s.ay / accel_sens_ * GRAVITY;
    msg.linear_acceleration.z = s.az / accel_sens_ * GRAVITY;

    // ---- 姿态：明确声明"没有" ----
    // REP-145 规定：无法提供某个量时，把对应 covariance 的第 0 个元素设为 -1。
    // 四元数本身给单位四元数（w=1），而不是全 0——全 0 不是合法四元数，
    // 下游若直接做归一化会除零。配合 -1 的语义，使用方会跳过这个字段。
    msg.orientation.w = 1.0;
    msg.orientation.x = 0.0;
    msg.orientation.y = 0.0;
    msg.orientation.z = 0.0;
    msg.orientation_covariance[0] = -1.0;

    // 另外两个协方差保持全 0：ROS 约定"全 0 = 协方差未知"，
    // 这正是实情——没有做过噪声标定，不该编造一个数字。
    pub_->publish(msg);

    // ---- 统计 ----
    // 每 print_every_ 个周期打一行，同时给出"实测频率"与"最大周期"。
    // 最大周期是判断有没有被其他进程挤压的直接证据：
    // 100Hz 下如果出现 30ms 的间隔，说明调度被打断了，需要绑核或提优先级。
    ++count_;
    const auto t_now = std::chrono::steady_clock::now();
    const double dt_ms =
      std::chrono::duration<double, std::milli>(t_now - t_last_).count();
    if (dt_ms > max_dt_ms_) {
      max_dt_ms_ = dt_ms;
    }
    t_last_ = t_now;

    if (print_every_ > 0 && count_ % print_every_ == 0) {
      const double elapsed =
        std::chrono::duration<double>(t_now - t_start_).count();
      const double hz = count_ / elapsed;
      RCLCPP_INFO(
        get_logger(), "%ld 帧 | %.1f Hz | 最大周期 %.1f ms | %.1f °C",
        static_cast<long>(count_), hz, max_dt_ms_, temperature(s.temp));
      max_dt_ms_ = 0.0;   // 每轮统计后清零，看的是"这一段的峰值"
    }
  }

  static std::string to_hex(int v)
  {
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%02X", v);
    return std::string(buf);
  }

  // ---- 参数缓存 ----
  std::string device_;
  int address_ = 0x68;
  std::string topic_;
  std::string frame_id_;
  double rate_hz_ = 100.0;
  int gyro_range_dps_ = 500;
  int accel_range_g_ = 2;
  int dlpf_ = 3;
  bool calibrate_ = true;
  int calib_samples_ = 200;
  double calib_max_std_ = 200.0;
  int print_every_ = 500;

  // ---- 换算系数（由量程决定，初始化时算好）----
  int gyro_idx_ = 1;
  int accel_idx_ = 0;
  double gyro_sens_ = 65.5;
  double accel_sens_ = 16384.0;

  // ---- 零偏 ----
  double bias_gx_ = 0.0;
  double bias_gy_ = 0.0;
  double bias_gz_ = 0.0;

  // ---- 运行时状态 ----
  int fd_ = -1;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int64_t count_ = 0;
  int64_t fail_ = 0;
  double max_dt_ms_ = 0.0;
  std::chrono::steady_clock::time_point t_start_;
  std::chrono::steady_clock::time_point t_last_;
};

}  // namespace vision_imu

// ============================================================================
// 入口
// ============================================================================
int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);

  try {
    auto node = std::make_shared<vision_imu::ImuNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    // 用独立 logger：此时节点可能根本没构造成功
    RCLCPP_FATAL(rclcpp::get_logger("vision_imu"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
