#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>

namespace sentinel_bridge
{

/**
 * @brief 键盘遥控。发 /cmd_vel。
 *
 * 按键 (按住才动, 松手 0.25 秒自动停):
 *   w / s   前进 / 后退
 *   a / d   左移 / 右移
 *   q / e   左转 / 右转
 *   空格    立即停
 *   + / =   加速     -   减速
 *   ESC     退出
 *
 * 注意: 必须在真正的终端里跑 (ros2 run 直接执行), 不能用 launch 静默启动,
 * 因为拿不到 tty 就没法读按键。需要图形环境时用 xterm -e 包一层。
 */
class KeyboardTeleop : public rclcpp::Node
{
public:
  explicit KeyboardTeleop(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("keyboard_teleop", options)
  {
    speed_ = declare_parameter<double>("speed", 1.0);
    turn_speed_ = declare_parameter<double>("turn_speed", 1.5);
    strafe_speed_ = declare_parameter<double>("strafe_speed", 1.0);
    key_timeout_ = declare_parameter<double>("key_timeout", 0.25);
    const std::string topic = declare_parameter<std::string>("topic", "/cmd_vel");

    if (::isatty(STDIN_FILENO) == 0) {
      RCLCPP_FATAL(
        get_logger(),
        "标准输入不是终端, 读不到按键。请直接在终端里 ros2 run, 或用 xterm -e 包一层。");
      throw std::runtime_error("no tty");
    }

    pub_ = create_publisher<geometry_msgs::msg::Twist>(topic, rclcpp::QoS(10));

    if (tcgetattr(STDIN_FILENO, &orig_) != 0) {
      throw std::runtime_error("tcgetattr failed");
    }
    termios raw = orig_;
    raw.c_lflag &= ~(ICANON | ECHO);          // 保留 ISIG, 让 Ctrl-C 还能用
    raw.c_iflag &= ~(IXON | ICRNL);
    raw.c_cc[VMIN] = 0;
    raw.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    raw_mode_ = true;

    const int flags = fcntl(STDIN_FILENO, F_GETFL, 0);
    fcntl(STDIN_FILENO, F_SETFL, flags | O_NONBLOCK);

    printHelp();

    last_key_ = std::chrono::steady_clock::now() - std::chrono::seconds(10);
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {tick();});
  }

  ~KeyboardTeleop() override
  {
    if (raw_mode_) {
      tcsetattr(STDIN_FILENO, TCSANOW, &orig_);
    }
    publishZero();
  }

private:
  void printHelp()
  {
    std::printf(
      "\n键盘遥控就绪 /cmd_vel\n"
      "  w/s 前进后退   a/d 左右平移   q/e 左右转\n"
      "  空格 停车      +/- 调速       ESC 退出\n"
      "  当前速度: 平移 %.1f m/s, 旋转 %.1f rad/s\n\n",
      speed_, turn_speed_);
    std::fflush(stdout);
  }

  void tick()
  {
    if (quit_) {
      publishZero();
      rclcpp::shutdown();
      return;
    }

    char buf[64];
    const ssize_t n = ::read(STDIN_FILENO, buf, sizeof(buf));
    if (n > 0) {
      for (ssize_t i = 0; i < n; ++i) {
        handleKey(buf[i]);
      }
    }

    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_key_).count();
    if (age > key_timeout_) {
      vx_ = 0.f;
      vy_ = 0.f;
      wz_ = 0.f;
    }
    publish();
  }

  void handleKey(char c)
  {
    switch (c) {
      case 'w': vx_ = static_cast<float>(speed_); break;
      case 's': vx_ = static_cast<float>(-speed_); break;
      case 'a': vy_ = static_cast<float>(strafe_speed_); break;
      case 'd': vy_ = static_cast<float>(-strafe_speed_); break;
      case 'q': wz_ = static_cast<float>(turn_speed_); break;
      case 'e': wz_ = static_cast<float>(-turn_speed_); break;
      case ' ':
        vx_ = vy_ = wz_ = 0.f;
        std::printf("[停止]\n");
        break;
      case '+':
      case '=':
        speed_ = std::min(speed_ * 1.2, 2.0);
        turn_speed_ = std::min(turn_speed_ * 1.2, 4.0);
        std::printf("[加速] 平移 %.2f m/s  旋转 %.2f rad/s\n", speed_, turn_speed_);
        break;
      case '-':
        speed_ = std::max(speed_ / 1.2, 0.1);
        turn_speed_ = std::max(turn_speed_ / 1.2, 0.2);
        std::printf("[减速] 平移 %.2f m/s  旋转 %.2f rad/s\n", speed_, turn_speed_);
        break;
      case 0x1B:
        quit_ = true;
        std::printf("[退出]\n");
        return;
      default:
        return;                        // 其他键不算"有输入", 不刷新 deadman
    }
    std::fflush(stdout);
    last_key_ = std::chrono::steady_clock::now();
  }

  void publish()
  {
    geometry_msgs::msg::Twist t;
    t.linear.x = vx_;
    t.linear.y = vy_;
    t.angular.z = wz_;
    pub_->publish(t);
  }

  void publishZero()
  {
    geometry_msgs::msg::Twist t;
    pub_->publish(t);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  termios orig_{};
  bool raw_mode_{false};
  bool quit_{false};

  double speed_{1.0};
  double turn_speed_{1.5};
  double strafe_speed_{1.0};
  double key_timeout_{0.25};
  float vx_{0.f};
  float vy_{0.f};
  float wz_{0.f};
  std::chrono::steady_clock::time_point last_key_{};
};

}  // namespace sentinel_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<sentinel_bridge::KeyboardTeleop>());
  } catch (const std::exception & e) {
    std::fprintf(stderr, "keyboard_teleop: %s\n", e.what());
  }
  rclcpp::shutdown();
  return 0;
}
