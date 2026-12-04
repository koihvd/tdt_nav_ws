#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

namespace sentinel_localization
{

/**
 * @brief 开机 / 复活时给 AMCL 喂一个确定的初始位姿。
 *
 * 为什么需要它:
 *   RM 场地是镜像对称的。如果让 AMCL 自己做全局定位, 它有相当概率收敛到对面半场,
 *   而且完全不报错。所以策略是 —— 永远不让它做全局定位, 开局直接写死位置。
 *
 * 用法:
 *   ros2 run sentinel_localization initial_pose_publisher \
 *     --ros-args -p x:=3.9 -p y:=7.5 -p yaw:=0.0
 */
class InitialPosePublisher : public rclcpp::Node
{
public:
  explicit InitialPosePublisher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("initial_pose_publisher", options)
  {
    const double x = declare_parameter<double>("x", 0.0);
    const double y = declare_parameter<double>("y", 0.0);
    const double yaw = declare_parameter<double>("yaw", 0.0);
    const std::string frame_id = declare_parameter<std::string>("frame_id", "map");
    const std::string topic = declare_parameter<std::string>("topic", "/initialpose");
    delay_ = declare_parameter<double>("delay", 2.0);
    repeat_ = static_cast<int>(declare_parameter<int64_t>("repeat", 5));
    const double interval = declare_parameter<double>("interval", 0.5);
    cov_xy_ = declare_parameter<double>("cov_xy", 0.25);
    cov_yaw_ = declare_parameter<double>("cov_yaw", 0.07);

    pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      topic, rclcpp::QoS(10));

    msg_.header.frame_id = frame_id;
    msg_.pose.pose.position.x = x;
    msg_.pose.pose.position.y = y;
    msg_.pose.pose.position.z = 0.0;
    msg_.pose.pose.orientation.z = std::sin(yaw * 0.5);
    msg_.pose.pose.orientation.w = std::cos(yaw * 0.5);

    for (int i = 0; i < 36; ++i) {
      msg_.pose.covariance[i] = 0.0;
    }
    msg_.pose.covariance[0] = cov_xy_ * cov_xy_;
    msg_.pose.covariance[7] = cov_xy_ * cov_xy_;
    msg_.pose.covariance[35] = cov_yaw_ * cov_yaw_;

    start_ = now();
    const double period = (interval > 0.05) ? interval : 0.5;
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period), [this]() {tick();});

    RCLCPP_INFO(
      get_logger(),
      "initial_pose_publisher: %.3f %.3f %.3f rad @ %s, 延迟 %.1fs 后发 %d 次",
      x, y, yaw, frame_id.c_str(), delay_, repeat_);
  }

private:
  void tick()
  {
    if (published_ >= repeat_) {
      timer_->cancel();
      return;
    }
    if ((now() - start_).seconds() < delay_) {
      return;
    }
    msg_.header.stamp = now();
    pub_->publish(msg_);
    ++published_;
    RCLCPP_INFO(get_logger(), "已发送初始位姿 (%d/%d)", published_, repeat_);
    if (published_ >= repeat_) {
      timer_->cancel();
      RCLCPP_INFO(get_logger(), "初始位姿发送完毕, 停止");
    }
  }

  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  geometry_msgs::msg::PoseWithCovarianceStamped msg_;
  rclcpp::Time start_;
  double delay_{2.0};
  int repeat_{5};
  int published_{0};
  double cov_xy_{0.25};
  double cov_yaw_{0.07};
};

}  // namespace sentinel_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentinel_localization::InitialPosePublisher>());
  rclcpp::shutdown();
  return 0;
}
