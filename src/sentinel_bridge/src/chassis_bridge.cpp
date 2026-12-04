#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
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
 * 上行: STM32 以 200 Hz 发 0x0002 帧 (34 字节, 6 floats: yaw pitch roll vx vy wz)
 * 下行: 本节点以 send_rate 发 0x0003 帧 (22 字节, 3 floats: vx vy wz)
 *
 * 安全:
 *   - 固件侧 100 ms 收不到合法帧就清零速度。所以本节点必须持续发, 不能只在有指令时发。
 *   - 本节点侧 /cmd_vel 超时 (cmd_timeout) 后发零。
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
    dry_run_ = declare_parameter<bool>("dry_run", false);
    enabled_ = declare_parameter<bool>("auto_enable", true);
    max_vx_ = static_cast<float>(declare_parameter<double>("max_vx", 2.0));
    max_vy_ = static_cast<float>(declare_parameter<double>("max_vy", 2.0));
    max_wz_ = static_cast<float>(declare_parameter<double>("max_wz", 4.0));

    // 轴向符号。同时作用于下发指令和上报速度, 保证 ROS 侧收发一致。
    // 实测哪个轴反了就把对应的设成 -1.0。
    sign_vx_ = static_cast<float>(declare_parameter<double>("sign_vx", 1.0));
    sign_vy_ = static_cast<float>(declare_parameter<double>("sign_vy", 1.0));
    sign_wz_ = static_cast<float>(declare_parameter<double>("sign_wz", 1.0));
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
      "chassis_bridge 启动: device=%s baud=%d send=%.0fHz timeout=%.2fs dry_run=%s enabled=%s sign=(%.0f,%.0f,%.0f)",
      device_.c_str(), baud_, send_rate_, cmd_timeout_,
      dry_run_ ? "true" : "false", enabled_ ? "true" : "false",
      sign_vx_, sign_vy_, sign_wz_);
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
    if (f.cmd_id != seasky::kCmdFeedback || f.data.size() < 6) {
      return;
    }
    const uint32_t n = ++rx_frames_;

    sentinel_interfaces::msg::ChassisState s;
    s.header.stamp = now();
    s.header.frame_id = "base_link";
    s.yaw = f.data[0];
    s.pitch = f.data[1];
    s.roll = f.data[2];
    s.vx = f.data[3] * sign_vx_;
    s.vy = f.data[4] * sign_vy_;
    s.wz = f.data[5] * sign_wz_;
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
    if (enabled_ && age < cmd_timeout_) {
      vx = clampf(cmd_vx_, -max_vx_, max_vx_) * sign_vx_;
      vy = clampf(cmd_vy_, -max_vy_, max_vy_) * sign_vy_;
      wz = clampf(cmd_wz_, -max_wz_, max_wz_) * sign_wz_;
    }

    const float data[3] = {vx, vy, wz};
    const auto frame = seasky::buildFrame(seasky::kCmdChassis, 0, data, 3);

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
  bool dry_run_{false};
  bool enabled_{true};
  float max_vx_{2.0f};
  float max_vy_{2.0f};
  float max_wz_{4.0f};
  float sign_vx_{1.0f};
  float sign_vy_{1.0f};
  float sign_wz_{1.0f};

  std::atomic<int> fd_{-1};
  std::atomic<bool> running_{false};
  std::thread reader_;
  seasky::Parser parser_;
  std::atomic<uint32_t> rx_frames_{0};

  float cmd_vx_{0.f};
  float cmd_vy_{0.f};
  float cmd_wz_{0.f};
  std::chrono::steady_clock::time_point last_cmd_time_{};
  std::chrono::steady_clock::time_point last_dry_log_{};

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
