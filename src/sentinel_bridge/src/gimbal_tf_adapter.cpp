#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2_ros/transform_broadcaster.h>

#include "sentinel_interfaces/msg/chassis_state.hpp"

namespace sentinel_bridge
{

namespace
{
constexpr double kTwoPi = 6.28318530717958647692;

double wrapYaw(double angle)
{
  return std::remainder(angle, kTwoPi);
}
}  // namespace

/**
 * @brief 把 FAST-LIO 的云台位姿换算成底盘位姿。
 *
 * FAST-LIO 输出 /Odometry_gimbal:
 *   odom -> gimbal_yaw_link
 *
 * 本节点结合 0x0004 上报的云台相对角，发布:
 *   /Odometry: odom -> base_link
 *   TF: odom -> base_link
 *   TF: base_link -> gimbal_yaw_link
 *
 * 云台角无效或超时时，不发布新的 odom -> base_link，防止底盘位姿用错角度。
 */
class GimbalTfAdapter : public rclcpp::Node
{
public:
  explicit GimbalTfAdapter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("gimbal_tf_adapter", options)
  {
    const std::string odom_topic = declare_parameter<std::string>(
      "odom_topic", "/Odometry_gimbal");
    const std::string output_odom_topic = declare_parameter<std::string>(
      "output_odom_topic", "/Odometry");
    const std::string state_topic = declare_parameter<std::string>(
      "state_topic", "/chassis/state");

    world_frame_ = declare_parameter<std::string>("world_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_link");
    gimbal_frame_ = declare_parameter<std::string>("gimbal_frame", "gimbal_yaw_link");
    gimbal_z_offset_ = declare_parameter<double>("gimbal_z_offset", 0.0011);
    gimbal_timeout_ = declare_parameter<double>("gimbal_timeout", 0.25);
    tf_lead_time_ = declare_parameter<double>("tf_lead_time", 0.15);
    stamp_mode_ = declare_parameter<std::string>("stamp_mode", "now");
    expect_inverted_mount_ = declare_parameter<bool>("expect_inverted_mount", true);

    // 下位机的"前进方向"跟着云台走（固件内部按 offset_angle 转到车体系），
    // 所以 base_link 直接定义成云台系最省事，也不用依赖 0x0004 的精度。
    // true = 云台就是车身（默认）；false = 云台是云台、车身是车身，需要减 θ。
    gimbal_is_base_ = declare_parameter<bool>("gimbal_is_base", true);

    if (!std::isfinite(gimbal_z_offset_)) {
      throw std::invalid_argument("gimbal_z_offset must be finite");
    }
    if (gimbal_timeout_ <= 0.0) {
      throw std::invalid_argument("gimbal_timeout must be positive");
    }
    if (tf_lead_time_ < 0.0 || tf_lead_time_ > 1.0) {
      throw std::invalid_argument("tf_lead_time must be in [0, 1]");
    }
    if (stamp_mode_ != "now" && stamp_mode_ != "input") {
      throw std::invalid_argument("stamp_mode must be 'now' or 'input'");
    }

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(
      output_odom_topic, rclcpp::QoS(20));
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    state_sub_ = create_subscription<sentinel_interfaces::msg::ChassisState>(
      state_topic, rclcpp::QoS(20),
      [this](sentinel_interfaces::msg::ChassisState::ConstSharedPtr msg) {
        onChassisState(msg);
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::QoS(20),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {
        onGimbalOdometry(msg);
      });

    RCLCPP_INFO(
      get_logger(),
      "gimbal_tf_adapter 启动: %s -> %s, 输入 %s, 云台基座 z=%.6fm timeout=%.2fs tf_lead=%.3fs stamp_mode=%s gimbal_is_base=%s",
      world_frame_.c_str(), base_frame_.c_str(), gimbal_frame_.c_str(),
      gimbal_z_offset_, gimbal_timeout_, tf_lead_time_, stamp_mode_.c_str(),
      gimbal_is_base_ ? "true" : "false");
  }

private:
  void onChassisState(const sentinel_interfaces::msg::ChassisState::ConstSharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    if (!msg->gimbal_rel_yaw_valid || !std::isfinite(msg->gimbal_rel_yaw)) {
      gimbal_yaw_valid_ = false;
      gimbal_yaw_rate_valid_ = false;
      return;
    }
    gimbal_yaw_ = wrapYaw(msg->gimbal_rel_yaw);
    gimbal_yaw_valid_ = true;
    if (msg->gimbal_rel_yaw_rate_valid && std::isfinite(msg->gimbal_rel_yaw_rate)) {
      gimbal_yaw_rate_ = msg->gimbal_rel_yaw_rate;
      gimbal_yaw_rate_valid_ = true;
    } else {
      gimbal_yaw_rate_ = 0.0;
      gimbal_yaw_rate_valid_ = false;
    }
    last_state_time_ = std::chrono::steady_clock::now();
  }

  bool readGimbalYaw(double & yaw, double & yaw_rate, bool & yaw_rate_valid)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    yaw_rate = 0.0;
    yaw_rate_valid = false;
    if (!gimbal_yaw_valid_) {
      return false;
    }
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - last_state_time_).count();
    if (age > gimbal_timeout_) {
      return false;
    }
    yaw = gimbal_yaw_;
    yaw_rate = gimbal_yaw_rate_;
    yaw_rate_valid = gimbal_yaw_rate_valid_;
    return true;
  }

  void onGimbalOdometry(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    if (msg->header.frame_id != world_frame_ ||
      msg->child_frame_id != gimbal_frame_)
    {
      logThrottled(
        "里程计坐标系不对: header.frame_id=%s child_frame_id=%s, 期望 %s -> %s",
        msg->header.frame_id.c_str(), msg->child_frame_id.c_str(),
        world_frame_.c_str(), gimbal_frame_.c_str());
      return;
    }

    double gimbal_yaw = 0.0;
    double gimbal_yaw_rate = 0.0;
    bool gimbal_yaw_rate_valid = false;
    const bool have_gimbal = readGimbalYaw(gimbal_yaw, gimbal_yaw_rate, gimbal_yaw_rate_valid);
    if (!gimbal_is_base_ && !have_gimbal) {
      // 只有"云台 ≠ 车身"时才依赖云台角。云台就是车身的情况下，
      // 云台角坏了也不影响位姿输出。
      logThrottled("云台相对角无效或超时，暂停发布 odom -> base_link");
      return;
    }
    if (!have_gimbal) {
      gimbal_yaw = 0.0;
      gimbal_yaw_rate = 0.0;
      gimbal_yaw_rate_valid = false;
    }

    tf2::Quaternion q_og(
      msg->pose.pose.orientation.x,
      msg->pose.pose.orientation.y,
      msg->pose.pose.orientation.z,
      msg->pose.pose.orientation.w);
    if (q_og.length2() < 1e-12) {
      logThrottled("云台里程计四元数无效，忽略本帧");
      return;
    }
    q_og.normalize();

    // 雷达倒装检测：只做一次，把"为什么要把 roll/pitch 扔掉"从隐式假设
    // 变成一条可观测的事实。装法变了或换车时会直接 WARN，不用再靠猜。
    if (!mount_checked_) {
      double roll_in = 0.0, pitch_in = 0.0, yaw_in = 0.0;
      tf2::Matrix3x3(q_og).getRPY(roll_in, pitch_in, yaw_in);
      const bool inverted = std::abs(std::abs(roll_in) - M_PI) < 0.3;
      mount_checked_ = true;
      if (inverted != expect_inverted_mount_) {
        RCLCPP_WARN(
          get_logger(),
          "装法和声明不一致: expect_inverted_mount=%s，实际输入 roll=%.1f°，但仍然按平面 yaw 投影",
          expect_inverted_mount_ ? "true" : "false", roll_in * 180.0 / M_PI);
      } else if (inverted) {
        RCLCPP_INFO(
          get_logger(),
          "雷达倒装已确认 (roll=%.1f°)，按平面 yaw 投影输出 base_link",
          roll_in * 180.0 / M_PI);
      } else {
        RCLCPP_INFO(
          get_logger(), "雷达正装 (roll=%.1f°)，仍按平面 yaw 投影输出 base_link",
          roll_in * 180.0 / M_PI);
      }
    }

    tf2::Quaternion q_bg;
    tf2::Vector3 p_bg;
    if (gimbal_is_base_) {
      // 云台就是车身：base_link 直接等于云台系，不减云台相对角、不加 z 偏置。
      q_bg.setRPY(0.0, 0.0, 0.0);
      p_bg = tf2::Vector3(0.0, 0.0, 0.0);
    } else {
      q_bg.setRPY(0.0, 0.0, gimbal_yaw);
      p_bg = tf2::Vector3(0.0, 0.0, gimbal_z_offset_);
    }

    const tf2::Vector3 p_og(
      msg->pose.pose.position.x,
      msg->pose.pose.position.y,
      msg->pose.pose.position.z);

    const tf2::Transform T_og(q_og, p_og);
    const tf2::Transform T_bg(q_bg, p_bg);
    const tf2::Transform T_ob = T_og * T_bg.inverse();

    const tf2::Vector3 p_ob = T_ob.getOrigin();
    const tf2::Quaternion q_ob = T_ob.getRotation();

    // FAST-LIO 的 IMU 装反时 roll 接近 180 度，直接交给 Nav2 会让 2D 位姿
    // 在万向锁附近跳变。这里按底盘前进轴投影成纯平面 yaw。
    const tf2::Matrix3x3 R_ob(q_ob);
    const tf2::Vector3 heading_ob = R_ob.getColumn(0);
    tf2::Quaternion q_ob_planar;
    q_ob_planar.setRPY(0.0, 0.0, wrapYaw(std::atan2(heading_ob.y(), heading_ob.x())));

    nav_msgs::msg::Odometry out;
    out.header = msg->header;
    // 时间戳有两种玩法，用 stamp_mode 选：
    //
    //   "now"   导航用。雷达时钟比主机慢约 1.35 s，而 /scan 被
    //           pointcloud_to_laserscan / scan_restamper 用接收时刻重新打过戳，
    //           所以 TF 也必须用接收时刻，否则 AMCL 在扫描时刻找不到
    //           odom -> base_link。
    //   "input" 建图用。建图链路里 /scan 沿用点云原始的雷达时间戳，
    //           TF 也必须用同一个时间戳，位姿和扫描才指向同一个物理时刻。
    //           用 "now" 会让每帧扫描配到一个 1.3 s 之前（甚至更早）的位姿上，
    //           推着车建出来的图会沿着运动方向糊掉。
    rclcpp::Time odom_stamp;
    if (stamp_mode_ == "input" && msg->header.stamp.sec != 0) {
      odom_stamp = rclcpp::Time(msg->header.stamp);
    } else {
      odom_stamp = this->now();
    }
    out.header.stamp = odom_stamp;
    // TF 再往前lead一点：扫描打戳和 TF 打戳几乎同时发生，谁先谁后没有保证。
    // TF 落后几毫秒时，tf2 会在代价地图的 message filter 里抛出
    // "extrapolation into the future"，那条 /scan 就被丢掉。
    // 让 TF 领先半个发布周期，扫描时刻永远落在 TF 历史窗口内部。
    const rclcpp::Time tf_stamp = odom_stamp + rclcpp::Duration::from_seconds(tf_lead_time_);
    out.header.frame_id = world_frame_;
    out.child_frame_id = base_frame_;

    out.pose.pose.position.x = p_ob.x();
    out.pose.pose.position.y = p_ob.y();
    out.pose.pose.position.z = p_ob.z();
    out.pose.pose.orientation.x = q_ob_planar.x();
    out.pose.pose.orientation.y = q_ob_planar.y();
    out.pose.pose.orientation.z = q_ob_planar.z();
    out.pose.pose.orientation.w = q_ob_planar.w();
    out.pose.covariance = msg->pose.covariance;

    const tf2::Matrix3x3 R_bg(q_bg);
    const tf2::Vector3 v_gimbal(
      msg->twist.twist.linear.x,
      msg->twist.twist.linear.y,
      msg->twist.twist.linear.z);
    const tf2::Vector3 w_gimbal(
      msg->twist.twist.angular.x,
      msg->twist.twist.angular.y,
      msg->twist.twist.angular.z);

    // 云台相对底盘的角速度必须从云台 IMU 角速度里扣掉，否则原地转云台会被当成底盘自旋。
    // 云台就是车身时不用扣：base_link 本来就跟着云台转。
    const double theta_dot =
      (!gimbal_is_base_ && gimbal_yaw_rate_valid) ? gimbal_yaw_rate : 0.0;
    const tf2::Vector3 w_base =
      R_bg * w_gimbal - tf2::Vector3(0.0, 0.0, theta_dot);

    // 两个原点只差 z，保留完整的杠杆项，避免以后改外参时公式失效。
    const tf2::Vector3 t_base_gimbal =
      gimbal_is_base_ ? tf2::Vector3(0.0, 0.0, 0.0)
                      : tf2::Vector3(0.0, 0.0, gimbal_z_offset_);
    const tf2::Vector3 v_base = R_bg * v_gimbal - w_base.cross(t_base_gimbal);

    out.twist = msg->twist;
    out.twist.twist.linear.x = v_base.x();
    out.twist.twist.linear.y = v_base.y();
    out.twist.twist.linear.z = v_base.z();
    out.twist.twist.angular.x = w_base.x();
    out.twist.twist.angular.y = w_base.y();
    out.twist.twist.angular.z = w_base.z();

    odom_pub_->publish(out);

    geometry_msgs::msg::TransformStamped tf_odom_base;
    tf_odom_base.header = out.header;
    tf_odom_base.header.stamp = tf_stamp;
    tf_odom_base.child_frame_id = base_frame_;
    tf_odom_base.transform.translation.x = p_ob.x();
    tf_odom_base.transform.translation.y = p_ob.y();
    tf_odom_base.transform.translation.z = p_ob.z();
    tf_odom_base.transform.rotation = out.pose.pose.orientation;

    geometry_msgs::msg::TransformStamped tf_base_gimbal;
    tf_base_gimbal.header.stamp = tf_stamp;
    tf_base_gimbal.header.frame_id = base_frame_;
    tf_base_gimbal.child_frame_id = gimbal_frame_;
    tf_base_gimbal.transform.translation.x = 0.0;
    tf_base_gimbal.transform.translation.y = 0.0;
    tf_base_gimbal.transform.translation.z = gimbal_z_offset_;
    tf_base_gimbal.transform.rotation.x = q_bg.x();
    tf_base_gimbal.transform.rotation.y = q_bg.y();
    tf_base_gimbal.transform.rotation.z = q_bg.z();
    tf_base_gimbal.transform.rotation.w = q_bg.w();

    tf_broadcaster_->sendTransform(tf_odom_base);
    tf_broadcaster_->sendTransform(tf_base_gimbal);
  }

  template<typename... Args>
  void logThrottled(const char * fmt, Args... args)
  {
    const auto now_t = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now_t - last_warn_time_).count() < 1.0) {
      return;
    }
    last_warn_time_ = now_t;
    RCLCPP_WARN(get_logger(), fmt, args...);
  }

  std::string world_frame_;
  std::string base_frame_;
  std::string gimbal_frame_;
  double gimbal_z_offset_{0.0011};
  double gimbal_timeout_{0.25};
  double tf_lead_time_{0.15};
  std::string stamp_mode_{"now"};
  bool expect_inverted_mount_{true};
  bool mount_checked_{false};
  bool gimbal_is_base_{true};

  std::mutex state_mutex_;
  double gimbal_yaw_{0.0};
  double gimbal_yaw_rate_{0.0};
  bool gimbal_yaw_valid_{false};
  bool gimbal_yaw_rate_valid_{false};
  std::chrono::steady_clock::time_point last_state_time_{};
  std::chrono::steady_clock::time_point last_warn_time_{};

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Subscription<sentinel_interfaces::msg::ChassisState>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace sentinel_bridge

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentinel_bridge::GimbalTfAdapter>());
  rclcpp::shutdown();
  return 0;
}
