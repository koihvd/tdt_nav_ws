#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <errno.h>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "sentinel_bridge/seasky.hpp"
#include "sentinel_interfaces/msg/chassis_state.hpp"

namespace sentinel_bridge
{

namespace
{
constexpr float kTwoPi = 6.28318530717958647692f;

float clampf(float v, float lo, float hi)
{
  return (v < lo) ? lo : ((v > hi) ? hi : v);
}

speed_t toSpeed(int baud)
{
  switch (baud) {
    case 9600: return B9600;
    case 57600: return B57600;
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B115200;
  }
}
}  // namespace

/**
 * @brief ROS 2 <-> STM32 底盘桥。协议与 WDU-Y-Crane-Sentry 固件一致 (Seasky)。
 *
 * 上行: STM32 以 200 Hz 发 0x0002 帧 (6 floats: yaw pitch roll vx vy wz)
 *       0x0004 帧用于上报云台相对底盘偏航角, flags bit0 表示角度有效。
 * 下行: 本节点以 send_rate 发 0x0003 帧 (3 floats: vx vy wz)
 *
 * 坐标约定:
 *   /cmd_vel 是 base_link 系。固件 0x0003 收的是云台/雷达系速度，所以下发前
 *   要按云台相对角旋转；0x0002 回传的 vx/vy 也要先转回 base_link。
 *
 * 安全:
 *   - 固件侧 100 ms 收不到合法帧就清零速度。所以本节点必须持续发, 不能只在有指令时发。
 *   - 本节点侧 /cmd_vel 超时 (cmd_timeout) 后发零。
 *   - 0x0004 缺失、无效或超时时发零，绝不拿 0 角度冒充有效云台角。
 *   - /base/stop 服务可以把输出钉死为零, 直到 /base/enable。
 */
class ChassisBridge : public rclcpp::Node
{
public:
  explicit ChassisBridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("chassis_bridge", options)
  {
    device_ = declare_parameter<std::string>("device", "/dev/ttyACM0");
    baud_ = static_cast<int>(declare_parameter<int64_t>("baud", 115200));
    send_rate_ = declare_parameter<double>("send_rate", 50.0);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.3);
    gimbal_timeout_ = declare_parameter<double>("gimbal_timeout", 0.25);
    gimbal_yaw_rate_max_ = static_cast<float>(
      declare_parameter<double>("gimbal_yaw_rate_max", 20.0));
    gimbal_yaw_rate_filter_alpha_ = static_cast<float>(
      declare_parameter<double>("gimbal_yaw_rate_filter_alpha", 0.35));
    dry_run_ = declare_parameter<bool>("dry_run", false);
    enabled_ = declare_parameter<bool>("auto_enable", true);
    max_vx_ = static_cast<float>(declare_parameter<double>("max_vx", 2.0));
    max_vy_ = static_cast<float>(declare_parameter<double>("max_vy", 2.0));
    max_wz_ = static_cast<float>(declare_parameter<double>("max_wz", 4.0));
    // 2026-12-15 恒速巡航：导航时（/cmd_vel 非零）把速度大小固定为 cruise_speed，
    // 只保留方向；/cmd_vel 为 0（停车）时照常停。默认关闭，在 bridge.yaml 里开。
    cruise_enabled_ = declare_parameter<bool>("cruise_enabled", false);
    cruise_speed_ = static_cast<float>(declare_parameter<double>("cruise_speed", 1.0));
    cruise_deadband_ = static_cast<float>(declare_parameter<double>("cruise_deadband", 0.08));
    // 允许在线改这三个参数（ros2 param set ...），不用重启
    add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "cruise_speed") {
            cruise_speed_ = static_cast<float>(p.as_double());
          } else if (p.get_name() == "cruise_enabled") {
            cruise_enabled_ = p.as_bool();
          } else if (p.get_name() == "cruise_deadband") {
            cruise_deadband_ = static_cast<float>(p.as_double());
          } else if (p.get_name() == "ros_chassis_mode") {
            // 2026-12-15: 允许在线切换导航模式，spin_guard 用它来在定位稳定后
            // 打开小陀螺（1），以及发散时退回（2）。
            const int m = static_cast<int>(p.as_int());
            if (m >= 0 && m <= 2) {
              ros_chassis_mode_ = m;
            } else {
              res.successful = false;
              res.reason = "ros_chassis_mode must be 0, 1 or 2";
            }
          } else if (p.get_name() == "gimbal_steer") {
            gimbal_steer_ = p.as_bool();
          }
        }
        return res;
      });

    // 轴向符号。同时作用于下发指令和上报速度, 保证 ROS 侧收发一致。
    // 实测哪个轴反了就把对应的设成 -1.0。
    sign_vx_ = static_cast<float>(declare_parameter<double>("sign_vx", 1.0));
    sign_vy_ = static_cast<float>(declare_parameter<double>("sign_vy", 1.0));
    sign_wz_ = static_cast<float>(declare_parameter<double>("sign_wz", 1.0));
    gimbal_yaw_sign_ = static_cast<float>(
      declare_parameter<double>("gimbal_yaw_sign", 1.0));

    // 下位机固件的"前进方向"是跟着云台走的：它收到的 vx/vy 就是云台/雷达系，
    // 内部再按 offset_angle 投影到车体系。所以上位机把 base_link 定义成云台系，
    // 收发都不需要额外旋转。true = 云台就是车身（默认）。
    // 只有当下位机改成"前进跟车头"时，才需要设 false，让本节点做 R(∓θ) 换算。
    gimbal_is_base_ = declare_parameter<bool>("gimbal_is_base", true);

    // 0x0003 的 flags bits[1:0]，对应固件的 Ros_Chassis_Mode_e：
    //   0 = 正常导航（用上位机的 wz）
    //   1 = 导航小陀螺（下位机自控旋转 + 动态降速，wz 被忽略）
    //   2 = 底盘跟随云台（下位机自动把车头对齐云台，wz 被清零）
    ros_chassis_mode_ = static_cast<int>(declare_parameter<int64_t>("ros_chassis_mode", 0));
    if (ros_chassis_mode_ < 0 || ros_chassis_mode_ > 2) {
      throw std::invalid_argument("ros_chassis_mode must be 0, 1 or 2");
    }

    // mode 2 下把 Nav2 的 wz 转成 0x0001 云台转角指令（云台转 → 底盘跟随）。
    gimbal_steer_ = declare_parameter<bool>("gimbal_steer", false);
    gimbal_steer_gain_ = static_cast<float>(
      declare_parameter<double>("gimbal_steer_gain", 1.0));
    if (gimbal_steer_gain_ <= 0.0f || gimbal_steer_gain_ > 10.0f) {
      throw std::invalid_argument("gimbal_steer_gain must be in (0, 10]");
    }
    if (gimbal_timeout_ <= 0.0) {
      throw std::invalid_argument("gimbal_timeout must be positive");
    }
    if (gimbal_yaw_rate_max_ <= 0.0f) {
      throw std::invalid_argument("gimbal_yaw_rate_max must be positive");
    }
    if (gimbal_yaw_rate_filter_alpha_ < 0.0f || gimbal_yaw_rate_filter_alpha_ > 1.0f) {
      throw std::invalid_argument("gimbal_yaw_rate_filter_alpha must be in [0, 1]");
    }
    if (std::abs(std::abs(gimbal_yaw_sign_) - 1.0f) > 1e-3f) {
      throw std::invalid_argument("gimbal_yaw_sign must be +1.0 or -1.0");
    }
    const std::string state_topic =
      declare_parameter<std::string>("state_topic", "/chassis/state");

    state_pub_ = create_publisher<sentinel_interfaces::msg::ChassisState>(
      state_topic, rclcpp::QoS(20));

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", rclcpp::QoS(10),
      [this](geometry_msgs::msg::Twist::SharedPtr msg) {onCmdVel(msg);});

    stop_srv_ = create_service<std_srvs::srv::Trigger>(
      "/base/stop",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        enabled_ = false;
        res->success = true;
        res->message = "底盘输出已锁定为零";
        RCLCPP_WARN(get_logger(), "/base/stop: 输出锁定为零");
      });

    enable_srv_ = create_service<std_srvs::srv::Trigger>(
      "/base/enable",
      [this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
        enabled_ = true;
        res->success = true;
        res->message = "底盘输出已使能";
        RCLCPP_INFO(get_logger(), "/base/enable: 输出已使能");
      });

    last_cmd_time_ = std::chrono::steady_clock::now() - std::chrono::seconds(10);

    const double period = (send_rate_ > 1.0) ? (1.0 / send_rate_) : 0.02;
    send_timer_ = create_wall_timer(
      std::chrono::duration<double>(period), [this]() {onSendTimer();});

    running_ = true;
    if (!dry_run_) {
      reader_ = std::thread([this]() {readerLoop();});
    }

    RCLCPP_INFO(
      get_logger(),
      "chassis_bridge 启动: device=%s baud=%d send=%.0fHz timeout=%.2fs "
      "gimbal_timeout=%.2fs dry_run=%s enabled=%s sign=(%.0f,%.0f,%.0f) gimbal_sign=%.0f",
      device_.c_str(), baud_, send_rate_, cmd_timeout_, gimbal_timeout_,
      dry_run_ ? "true" : "false", enabled_ ? "true" : "false",
      sign_vx_, sign_vy_, sign_wz_, gimbal_yaw_sign_);

    if (ros_chassis_mode_ != 0) {
      RCLCPP_WARN(
        get_logger(),
        "ros_chassis_mode=%d: 下位机会忽略 Nav2 的 wz（%s）。"
        "mode 1=下位机自控小陀螺, mode 2=底盘自动跟随云台，车只能平移。",
        ros_chassis_mode_, ros_chassis_mode_ == 1 ? "自旋" : "对齐车头");
    }
  }

  ~ChassisBridge() override
  {
    running_ = false;
    if (reader_.joinable()) {
      reader_.join();
    }
    closeSerial();
  }

private:
  // ---------------------------------------------------------------- 串口

  bool tryOpen()
  {
    const int fd = ::open(device_.c_str(), O_RDWR | O_NOCTTY);
    if (fd < 0) {
      return false;
    }
    termios tio{};
    if (tcgetattr(fd, &tio) != 0) {
      ::close(fd);
      return false;
    }
    cfmakeraw(&tio);
    const speed_t sp = toSpeed(baud_);
    cfsetispeed(&tio, sp);
    cfsetospeed(&tio, sp);
    tio.c_cflag |= (CLOCAL | CREAD);
    tio.c_cflag &= ~CRTSCTS;
    tio.c_cc[VMIN] = 0;
    tio.c_cc[VTIME] = 1;              // 100ms 超时, 让读线程能定期检查 running_
    if (tcsetattr(fd, TCSANOW, &tio) != 0) {
      ::close(fd);
      return false;
    }
    tcflush(fd, TCIOFLUSH);

    fd_.store(fd);
    RCLCPP_INFO(get_logger(), "串口已打开: %s", device_.c_str());
    return true;
  }

  void closeSerial()
  {
    const int fd = fd_.exchange(-1);
    if (fd >= 0) {
      ::close(fd);
      RCLCPP_WARN(get_logger(), "串口已关闭: %s", device_.c_str());
    }
  }

  void readerLoop()
  {
    std::vector<uint8_t> buf(512);
    while (running_) {
      const int fd = fd_.load();
      if (fd < 0) {
        if (!tryOpen()) {
          std::this_thread::sleep_for(std::chrono::milliseconds(500));
        }
        continue;
      }
      const ssize_t n = ::read(fd, buf.data(), buf.size());
      if (n > 0) {
        parser_.feed(buf.data(), static_cast<size_t>(n));
        seasky::Frame f;
        while (parser_.next(f)) {
          handleFrame(f);
        }
      } else if (n < 0 && errno != EAGAIN && errno != EINTR) {
        closeSerial();
      }
      // n == 0 是 VTIME 超时, 正常
    }
  }

  // ---------------------------------------------------------------- 收帧

  void handleFrame(const seasky::Frame & f)
  {
    if (f.cmd_id == seasky::kCmdGimbal) {
      handleGimbalFrame(f);
      return;
    }
    if (f.cmd_id != seasky::kCmdFeedback || f.data.size() < 6) {
      return;
    }
    const uint32_t n = ++rx_frames_;

    float gimbal_yaw = 0.f;
    float gimbal_yaw_rate = 0.f;
    bool gimbal_yaw_rate_valid = false;
    bool gimbal_valid = readGimbalYaw(
      gimbal_yaw, &gimbal_yaw_rate, &gimbal_yaw_rate_valid);

    sentinel_interfaces::msg::ChassisState s;
    s.header.stamp = now();
    s.header.frame_id = "base_link";
    s.yaw = f.data[0];
    s.pitch = f.data[1];
    s.roll = f.data[2];
    s.gimbal_rel_yaw = gimbal_yaw;
    s.gimbal_rel_yaw_rate = gimbal_yaw_rate;
    s.gimbal_rel_yaw_valid = gimbal_valid;
    s.gimbal_rel_yaw_rate_valid = gimbal_yaw_rate_valid;

    if (gimbal_is_base_) {
      // 云台就是车身：下位机的"前进"本来就跟着云台走（固件内部按 offset_angle
      // 转到车体系），上位机不需要再换算，直接照原样上报。
      s.vx = f.data[3] * sign_vx_;
      s.vy = f.data[4] * sign_vy_;
      s.wz = f.data[5] * sign_wz_;
    } else if (gimbal_valid) {
      const float vx_gimbal = f.data[3] * sign_vx_;
      const float vy_gimbal = f.data[4] * sign_vy_;
      const float c = std::cos(gimbal_yaw);
      const float sn = std::sin(gimbal_yaw);
      s.vx = c * vx_gimbal - sn * vy_gimbal;
      s.vy = sn * vx_gimbal + c * vy_gimbal;
      s.wz = f.data[5] * sign_wz_;
    } else {
      s.vx = 0.f;
      s.vy = 0.f;
      s.wz = 0.f;
    }

    s.ros_ctrl_active = ((f.flags >> 4) & 0x1U) != 0;
    s.enemy_color = static_cast<uint8_t>(f.flags & 0x3U);
    s.work_mode = static_cast<uint8_t>((f.flags >> 2) & 0x3U);
    s.bullet_speed = static_cast<uint8_t>((f.flags >> 8) & 0xFFU);
    s.connected = true;
    s.rx_frames = n;
    s.crc_errors = parser_.crcErrors();
    state_pub_->publish(s);

    if (n == 1) {
      RCLCPP_INFO(get_logger(), "收到第一帧底盘回传, 链路通");
    }
  }

  void handleGimbalFrame(const seasky::Frame & f)
  {
    if (f.data.empty()) {
      return;
    }
    const bool valid = ((f.flags & 0x1U) != 0U) && std::isfinite(f.data[0]);
    const auto now_t = std::chrono::steady_clock::now();

    float angle = 0.f;
    float angle_rate = 0.f;
    bool angle_rate_valid = false;
    if (valid) {
      angle = std::remainder(f.data[0] * gimbal_yaw_sign_, kTwoPi);

      std::lock_guard<std::mutex> lock(gimbal_mutex_);
      if (gimbal_rel_yaw_valid_) {
        const double dt = std::chrono::duration<double>(now_t - last_gimbal_time_).count();
        if (dt > 1e-4 && dt < gimbal_timeout_) {
          const float raw_rate = clampf(
            static_cast<float>(std::remainder(angle - gimbal_rel_yaw_, kTwoPi) / dt),
            -gimbal_yaw_rate_max_, gimbal_yaw_rate_max_);
          if (gimbal_rel_yaw_rate_valid_) {
            angle_rate = gimbal_yaw_rate_filter_alpha_ * raw_rate +
              (1.0f - gimbal_yaw_rate_filter_alpha_) * gimbal_rel_yaw_rate_;
          } else {
            angle_rate = raw_rate;
          }
          angle_rate_valid = true;
        }
      }

      gimbal_rel_yaw_ = angle;
      gimbal_rel_yaw_rate_ = angle_rate;
      gimbal_rel_yaw_rate_valid_ = angle_rate_valid;
      gimbal_rel_yaw_valid_ = true;
      last_gimbal_time_ = now_t;
      return;
    }

    std::lock_guard<std::mutex> lock(gimbal_mutex_);
    gimbal_rel_yaw_ = 0.f;
    gimbal_rel_yaw_rate_ = 0.f;
    gimbal_rel_yaw_valid_ = false;
    gimbal_rel_yaw_rate_valid_ = false;
    last_gimbal_time_ = now_t;
  }

  bool readGimbalYaw(float & angle, float * angle_rate = nullptr,
    bool * angle_rate_valid = nullptr)
  {
    if (angle_rate) {
      *angle_rate = 0.f;
    }
    if (angle_rate_valid) {
      *angle_rate_valid = false;
    }

    std::lock_guard<std::mutex> lock(gimbal_mutex_);
    if (!gimbal_rel_yaw_valid_) {
      return false;
    }
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_gimbal_time_).count();
    if (age > gimbal_timeout_) {
      return false;
    }
    angle = gimbal_rel_yaw_;
    if (angle_rate) {
      *angle_rate = gimbal_rel_yaw_rate_;
    }
    if (angle_rate_valid) {
      *angle_rate_valid = gimbal_rel_yaw_rate_valid_;
    }
    return true;
  }

  // ---------------------------------------------------------------- 发帧

  void onCmdVel(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    cmd_vx_ = static_cast<float>(msg->linear.x);
    cmd_vy_ = static_cast<float>(msg->linear.y);
    cmd_wz_ = static_cast<float>(msg->angular.z);
    last_cmd_time_ = std::chrono::steady_clock::now();
  }

  void onSendTimer()
  {
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_cmd_time_).count();

    float vx = 0.f;
    float vy = 0.f;
    float wz = 0.f;
    float gimbal_yaw = 0.f;
    const bool gimbal_valid = readGimbalYaw(gimbal_yaw);
    // 恒速巡航：控制器给出的平移速度超过 deadband 时，把模长固定为 cruise_speed
    // （方向不变）；低于 deadband 视为停车。障碍物附近的减速会被抹平。
    float cvx = cmd_vx_;
    float cvy = cmd_vy_;
    if (cruise_enabled_ && cruise_speed_ > 0.f) {
      const float mag = std::sqrt(cvx * cvx + cvy * cvy);
      if (mag >= cruise_deadband_) {
        const float k = cruise_speed_ / mag;
        cvx *= k;
        cvy *= k;
      } else {
        cvx = 0.f;
        cvy = 0.f;
      }
    }
    if (gimbal_is_base_) {
      // 云台就是车身：下位机固件自己会把"云台系速度"投影到车体系，
      // 所以这里原样下发，不做任何旋转。
      if (enabled_ && age < cmd_timeout_) {
        vx = clampf(cvx, -max_vx_, max_vx_) * sign_vx_;
        vy = clampf(cvy, -max_vy_, max_vy_) * sign_vy_;
        wz = clampf(cmd_wz_, -max_wz_, max_wz_) * sign_wz_;
      }
    } else if (!gimbal_valid && enabled_ && age < cmd_timeout_) {
      const auto now_t = std::chrono::steady_clock::now();
      if (std::chrono::duration<double>(now_t - last_gimbal_wait_log_).count() > 1.0) {
        last_gimbal_wait_log_ = now_t;
        RCLCPP_WARN(get_logger(), "云台角度缺失或超时, 底盘输出强制为零");
      }
    } else if (enabled_ && gimbal_valid && age < cmd_timeout_) {
      const float c = std::cos(gimbal_yaw);
      const float sn = std::sin(gimbal_yaw);

      // base_link -> gimbal_yaw_link: R(-gimbal_rel_yaw) * v_base
      const float vx_gimbal = c * cvx + sn * cvy;
      const float vy_gimbal = -sn * cvx + c * cvy;

      vx = clampf(vx_gimbal, -max_vx_, max_vx_) * sign_vx_;
      vy = clampf(vy_gimbal, -max_vy_, max_vy_) * sign_vy_;
      wz = clampf(cmd_wz_, -max_wz_, max_wz_) * sign_wz_;
    }

    const float data[3] = {vx, vy, wz};
    const auto frame = seasky::buildFrame(
      seasky::kCmdChassis, static_cast<uint16_t>(ros_chassis_mode_), data, 3);

    // mode 2（底盘跟随云台）下固件会把 wz 清零，车头只跟着云台走。
    // 想用 Nav2 的 wz 转车，就只能把这部分角速度转成"云台相对转角指令"
    // (0x0001)，云台转了底盘自然跟过去。
    //   0x0001 载荷: [pitch_delta, yaw_delta]（度，相对量，单帧限幅 ±90°）
    //   flags: bits[1:0]=fire_mode, bits[3:2]=target_state（必须 != 0 才会被采用）
    std::vector<uint8_t> aim_frame;
    if (gimbal_steer_ && ros_chassis_mode_ == 2) {
      // gain 直接放大云台转角指令。稳态下底盘转速 ≈ gain × wz，
      // 而云台领先角 ≈ sqrt(gain × wz / 1.5)，所以 gain 越大转得越快、
      // 但云台和车体的朝向差也越大。
      const float delta_deg = clampf(
        cmd_wz_ * gimbal_steer_gain_ * static_cast<float>(1.0 / send_rate_) * 57.29578f,
        -20.0f, 20.0f);
      // 关键：即使不转弯（delta=0）也要每个周期发。
      // 固件里 yaw 设定值是 "当前 YawTotalAngle + delta"，只有收到 0x0001 才会刷新；
      // 不发的时候设定值停在旧值上，云台会慢慢往回drift（实测 5°/s）。
      // 因为 base_link 就是云台，云台一转整个里程计航向就跟着转，扫描全糊。
      const float aim[2] = {0.0f, delta_deg};
      aim_frame = seasky::buildFrame(
        seasky::kCmdAim, 0x0004U /*target_state=1 << 2*/, aim, 2);
    }

    if (dry_run_) {
      logFrame(frame, vx, vy, wz);
      return;
    }
    const int fd = fd_.load();
    if (fd < 0) {
      return;
    }
    const ssize_t w = ::write(fd, frame.data(), frame.size());
    if (w != static_cast<ssize_t>(frame.size())) {
      closeSerial();
      return;
    }
    if (!aim_frame.empty()) {
      const ssize_t w2 = ::write(fd, aim_frame.data(), aim_frame.size());
      if (w2 != static_cast<ssize_t>(aim_frame.size())) {
        closeSerial();
      }
    }
  }

  void logFrame(const std::vector<uint8_t> & f, float vx, float vy, float wz)
  {
    const auto now_t = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now_t - last_dry_log_).count() < 1.0) {
      return;
    }
    last_dry_log_ = now_t;
    char hex[3 * 32 + 1] = {0};
    const size_t n = (f.size() < 24) ? f.size() : 24;
    for (size_t i = 0; i < n; ++i) {
      std::snprintf(hex + i * 3, 4, "%02X ", f[i]);
    }
    RCLCPP_INFO(
      get_logger(), "dry_run 帧(%zuB) vx=%.2f vy=%.2f wz=%.2f | %s",
      f.size(), vx, vy, wz, hex);
  }

  // ---------------------------------------------------------------- 成员

  std::string device_;
  int baud_{115200};
  double send_rate_{50.0};
  double cmd_timeout_{0.3};
  double gimbal_timeout_{0.25};
  float gimbal_yaw_rate_max_{20.0f};
  float gimbal_yaw_rate_filter_alpha_{0.35f};
  bool dry_run_{false};
  bool enabled_{true};
  float max_vx_{2.0f};
  bool cruise_enabled_{false};
  float cruise_speed_{1.0f};
  float cruise_deadband_{0.08f};
  float max_vy_{2.0f};
  float max_wz_{4.0f};
  float sign_vx_{1.0f};
  float sign_vy_{1.0f};
  float sign_wz_{1.0f};
  float gimbal_yaw_sign_{1.0f};
  bool gimbal_is_base_{true};
  int ros_chassis_mode_{0};
  bool gimbal_steer_{false};
  float gimbal_steer_gain_{1.0f};

  std::atomic<int> fd_{-1};
  std::atomic<bool> running_{false};
  std::thread reader_;
  seasky::Parser parser_;
  std::atomic<uint32_t> rx_frames_{0};

  std::mutex gimbal_mutex_;
  float gimbal_rel_yaw_{0.f};
  float gimbal_rel_yaw_rate_{0.f};
  bool gimbal_rel_yaw_valid_{false};
  bool gimbal_rel_yaw_rate_valid_{false};
  std::chrono::steady_clock::time_point last_gimbal_time_{};

  float cmd_vx_{0.f};
  float cmd_vy_{0.f};
  float cmd_wz_{0.f};
  std::chrono::steady_clock::time_point last_cmd_time_{};
  std::chrono::steady_clock::time_point last_dry_log_{};
  std::chrono::steady_clock::time_point last_gimbal_wait_log_{};

  rclcpp::Publisher<sentinel_interfaces::msg::ChassisState>::SharedPtr state_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr enable_srv_;
  rclcpp::TimerBase::SharedPtr send_timer_;
};

}  // namespace sentinel_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentinel_bridge::ChassisBridge>());
  rclcpp::shutdown();
  return 0;
}
