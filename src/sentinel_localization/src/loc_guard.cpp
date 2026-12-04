#include "sentinel_localization/loc_guard.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>

#include <tf2/exceptions.h>
#include <tf2/time.h>

namespace sentinel_localization
{

namespace
{
using Status = sentinel_interfaces::msg::LocalizationStatus;

double yawFromQuat(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(
    2.0 * (q.w * q.z + q.x * q.y),
    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}

SE2 inv(const SE2 & a)
{
  const double c = std::cos(a.th);
  const double s = std::sin(a.th);
  return SE2{-c * a.x - s * a.y, s * a.x - c * a.y, -a.th};
}

SE2 mul(const SE2 & a, const SE2 & b)
{
  const double c = std::cos(a.th);
  const double s = std::sin(a.th);
  return SE2{a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y, a.th + b.th};
}

SE2 fromTransform(const geometry_msgs::msg::Transform & t)
{
  return SE2{t.translation.x, t.translation.y, yawFromQuat(t.rotation)};
}
}  // namespace

// ------------------------------------------------------------------ 构造

LocGuard::LocGuard(const rclcpp::NodeOptions & options)
: Node("loc_guard", options)
{
  map_frame_ = declare_parameter<std::string>("map_frame", map_frame_);
  odom_frame_ = declare_parameter<std::string>("odom_frame", odom_frame_);
  base_frame_ = declare_parameter<std::string>("base_frame", base_frame_);

  const std::string scan_topic =
    declare_parameter<std::string>("scan_topic", "/scan");
  const std::string map_topic =
    declare_parameter<std::string>("map_topic", "/map");
  const std::string pose_topic =
    declare_parameter<std::string>("amcl_pose_topic", "/amcl_pose");
  const std::string status_topic =
    declare_parameter<std::string>("status_topic", "/localization/status");
  const double rate = declare_parameter<double>("rate", 5.0);

  max_dist_ = declare_parameter<double>("max_dist", max_dist_);
  score_lost_ = declare_parameter<double>("score_lost", score_lost_);
  score_ok_ = declare_parameter<double>("score_ok", score_ok_);
  jump_lost_ = declare_parameter<double>("jump_lost", jump_lost_);
  jump_warn_ = declare_parameter<double>("jump_warn", jump_warn_);
  cov_warn_ = declare_parameter<double>("cov_warn", cov_warn_);
  min_valid_beams_ = static_cast<int>(declare_parameter<int64_t>("min_valid_beams", 30));
  scan_timeout_ = declare_parameter<double>("scan_timeout", scan_timeout_);
  bad_to_degrade_ = static_cast<int>(declare_parameter<int64_t>("bad_to_degrade", 2));
  bad_to_lost_ = static_cast<int>(declare_parameter<int64_t>("bad_to_lost", 4));
  good_to_recover_ = static_cast<int>(declare_parameter<int64_t>("good_to_recover", 10));

  buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_);

  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic, rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::SharedPtr msg) {onScan(msg);});

  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
    map_topic, rclcpp::QoS(1).transient_local().reliable(),
    [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) {onMap(msg);});

  pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    pose_topic, rclcpp::QoS(10),
    [this](geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {onAmclPose(msg);});

  status_pub_ = create_publisher<Status>(status_topic, rclcpp::QoS(10));

  const double period = (rate > 0.1) ? (1.0 / rate) : 0.2;
  timer_ = create_wall_timer(
    std::chrono::duration<double>(period), [this]() {tick();});

  RCLCPP_INFO(
    get_logger(),
    "loc_guard 启动: scan=%s map=%s pose=%s status=%s rate=%.1fHz",
    scan_topic.c_str(), map_topic.c_str(), pose_topic.c_str(),
    status_topic.c_str(), rate);
}

// ------------------------------------------------------------------ 回调

void LocGuard::onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
{
  scan_ = msg;
  last_scan_rx_ = now();       // 按"到达"计时，不看 header.stamp
}

void LocGuard::onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg)
{
  if (map_ == nullptr) {
    RCLCPP_INFO(
      get_logger(), "收到地图: %ux%u @ %.3f m/格, origin=(%.2f, %.2f)",
      msg->info.width, msg->info.height, msg->info.resolution,
      msg->info.origin.position.x, msg->info.origin.position.y);
  }
  map_ = msg;
  buildDistanceField();
}

void LocGuard::onAmclPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
{
  const auto & c = msg->pose.covariance;
  const double var = 0.5 * (c[0] + c[7]);
  cov_xy_ = static_cast<float>(std::sqrt(std::max(0.0, var)));
  last_pose_rx_ = now();
}

// ------------------------------------------------------------------ 评分

void LocGuard::buildDistanceField()
{
  const int w = static_cast<int>(map_->info.width);
  const int h = static_cast<int>(map_->info.height);
  const double res = map_->info.resolution;
  if (w <= 0 || h <= 0 || res <= 0.0) {
    dist_.clear();
    return;
  }

  const float kInf = 1e9f;
  dist_.assign(static_cast<size_t>(w) * static_cast<size_t>(h), kInf);
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      if (map_->data[static_cast<size_t>(y) * w + x] > 50) {
        dist_[static_cast<size_t>(y) * w + x] = 0.f;
      }
    }
  }

  // 两遍 chamfer 距离变换, 得到"到最近障碍的格数"
  const float d1 = 1.f;
  const float d2 = 1.41421356f;
  for (int y = 0; y < h; ++y) {
    for (int x = 0; x < w; ++x) {
      const size_t i = static_cast<size_t>(y) * w + x;
      if (dist_[i] == 0.f) {continue;}
      float best = dist_[i];
      if (x > 0) {best = std::min(best, dist_[i - 1] + d1);}
      if (y > 0) {best = std::min(best, dist_[i - w] + d1);}
      if (x > 0 && y > 0) {best = std::min(best, dist_[i - w - 1] + d2);}
      if (x + 1 < w && y > 0) {best = std::min(best, dist_[i - w + 1] + d2);}
      dist_[i] = best;
    }
  }
  for (int y = h - 1; y >= 0; --y) {
    for (int x = w - 1; x >= 0; --x) {
      const size_t i = static_cast<size_t>(y) * w + x;
      if (dist_[i] == 0.f) {continue;}
      float best = dist_[i];
      if (x + 1 < w) {best = std::min(best, dist_[i + 1] + d1);}
      if (y + 1 < h) {best = std::min(best, dist_[i + w] + d1);}
      if (x + 1 < w && y + 1 < h) {best = std::min(best, dist_[i + w + 1] + d2);}
      if (x > 0 && y + 1 < h) {best = std::min(best, dist_[i + w - 1] + d2);}
      dist_[i] = best;
    }
  }

  // 格 -> 米, 并截断到 max_dist_
  const float cap_cells = static_cast<float>(max_dist_ / res);
  for (auto & d : dist_) {
    d = std::min(d, cap_cells) * static_cast<float>(res);
  }
}

float LocGuard::computeScore(
  const sensor_msgs::msg::LaserScan & scan,
  const SE2 & map_base,
  uint16_t & valid_beams) const
{
  valid_beams = 0;
  if (map_ == nullptr || dist_.empty() || scan.ranges.empty()) {
    return -1.f;
  }
  const double res = map_->info.resolution;
  if (res <= 0.0) {
    return -1.f;
  }
  const double ox = map_->info.origin.position.x;
  const double oy = map_->info.origin.position.y;
  const int w = static_cast<int>(map_->info.width);
  const int h = static_cast<int>(map_->info.height);

  const double c = std::cos(map_base.th);
  const double s = std::sin(map_base.th);
  const double rmax = std::isfinite(scan.range_max) ? scan.range_max : 12.0;
  const float cap = static_cast<float>(max_dist_);

  float sum = 0.f;
  int total = 0;
  for (size_t k = 0; k < scan.ranges.size(); ++k) {
    const float r = scan.ranges[k];
    if (!std::isfinite(r) || r < scan.range_min + 1e-3f) {
      continue;
    }
    if (r > rmax * 0.95) {
      continue;                       // 打到空处, 这个方向没有参照物, 不参与评分
    }
    const double a = scan.angle_min + scan.angle_increment * static_cast<double>(k);
    const double bx = r * std::cos(a);
    const double by = r * std::sin(a);
    const double mx = map_base.x + c * bx - s * by;
    const double my = map_base.y + s * bx + c * by;

    const int gx = static_cast<int>(std::floor((mx - ox) / res));
    const int gy = static_cast<int>(std::floor((my - oy) / res));
    if (gx < 0 || gy < 0 || gx >= w || gy >= h) {
      continue;
    }
    ++total;
    const float d = dist_[static_cast<size_t>(gy) * w + gx];
    // 端点离墙越近得分越高; 超过 max_dist 记 0 分
    sum += (1.f - std::min(d, cap) / cap);
  }

  valid_beams = static_cast<uint16_t>(std::min<size_t>(static_cast<size_t>(total), 65535));
  if (total < min_valid_beams_) {
    return -1.f;                      // 有效束太少, 这帧不做判断
  }
  return sum / static_cast<float>(total);
}
// ------------------------------------------------------------------ 主循环

void LocGuard::tick()
{
  if (map_ == nullptr) {
    publishStatus(Status::STATE_UNKNOWN, -1.f, cov_xy_, 0.f, 0, "等待地图");
    return;
  }
  if (scan_ == nullptr || scan_->header.stamp.sec == 0) {
    publishStatus(Status::STATE_UNKNOWN, -1.f, cov_xy_, 0.f, 0, "等待激光");
    return;
  }

  // 注意: 这里比的是"上一次收到激光的本地时刻"，不是消息头的时间戳。
  // MID360 的时钟和主机差 1.3~1.5s，比时间戳会把正常帧全判成超时。
  if ((now() - last_scan_rx_).seconds() > scan_timeout_) {
    publishStatus(Status::STATE_LOST, -1.f, cov_xy_, 0.f, 0, "激光超时");
    return;
  }

  geometry_msgs::msg::TransformStamped t_map;
  geometry_msgs::msg::TransformStamped t_odom;
  try {
    t_map = buffer_->lookupTransform(map_frame_, base_frame_, tf2::TimePointZero);
    t_odom = buffer_->lookupTransform(odom_frame_, base_frame_, tf2::TimePointZero);
  } catch (const tf2::TransformException & ex) {
    publishStatus(
      Status::STATE_UNKNOWN, -1.f, cov_xy_, 0.f, 0,
      std::string("TF 缺失: ") + ex.what());
    return;
  }

  const SE2 cur_map = fromTransform(t_map.transform);
  const SE2 cur_odom = fromTransform(t_odom.transform);

  // jump: map 的增量 与 odom 的增量 之间的残差。
  // 正常跟踪时两者几乎一致 -> 接近 0;
  // AMCL 突然把位姿拽到别处(比如镜像位置) -> 两者差一个大数。
  float jump = 0.f;
  if (has_prev_) {
    const SE2 d_map = mul(inv(prev_map_base_), cur_map);
    const SE2 d_odom = mul(inv(prev_odom_base_), cur_odom);
    const SE2 res = mul(inv(d_odom), d_map);
    jump = static_cast<float>(std::hypot(res.x, res.y));
  }
  prev_map_base_ = cur_map;
  prev_odom_base_ = cur_odom;
  has_prev_ = true;

  uint16_t valid = 0;
  const float score = computeScore(*scan_, cur_map, valid);

  const bool score_bad = (score >= 0.f) && (score < static_cast<float>(score_lost_));
  const bool score_warn = (score >= 0.f) && (score < static_cast<float>(score_ok_));
  const bool jump_bad = jump > static_cast<float>(jump_lost_);
  const bool jump_warn = jump > static_cast<float>(jump_warn_);
  // 协方差只在上报后 3 秒内有效。车静止时 AMCL 不会重发 /amcl_pose，
  // 一直拿旧协方差判会误报降级（手动置位后会一直 DEGRADED）。
  const bool cov_fresh = (now() - last_pose_rx_).seconds() < 3.0;
  const bool cov_warn =
    cov_fresh && (cov_xy_ >= 0.f) && (cov_xy_ > static_cast<float>(cov_warn_));

  const bool bad = score_bad || jump_bad;
  const bool warn = !bad && (score_warn || jump_warn || cov_warn);

  if (bad) {
    ++bad_count_;
    good_count_ = 0;
  } else if (warn) {
    good_count_ = 0;
    if (bad_count_ >= bad_to_lost_) {
      --bad_count_;                   // 已经 LOST 时, 可疑帧让它缓慢降级, 否则会永久卡死
    } else if (bad_count_ < bad_to_degrade_) {
      ++bad_count_;                   // 还没降级时, 可疑帧累积到降级
    }
  } else {
    ++good_count_;
    bad_count_ = 0;                   // 好帧立刻清空坏计数。
                                      // 原来只在恢复成 NORMAL 时才清零, 结果一旦降级就永远回不来。
  }

  if (bad_count_ >= bad_to_lost_) {
    state_ = Status::STATE_LOST;
  } else if (bad_count_ >= bad_to_degrade_) {
    state_ = Status::STATE_DEGRADED;
  } else if (good_count_ >= good_to_recover_) {
    state_ = Status::STATE_NORMAL;
    bad_count_ = 0;
  }

  std::string reason;
  if (state_ == Status::STATE_LOST) {
    reason = bad ? "激光与地图严重不符或位姿跳变" : "连续异常";
  } else if (state_ == Status::STATE_DEGRADED) {
    if (score_warn) {
      reason = "激光吻合度偏低";
    } else if (jump_warn) {
      reason = "检测到位姿跳变";
    } else if (cov_warn) {
      reason = "协方差偏大";
    } else {
      reason = "恢复观察中";
    }
  } else if (state_ == Status::STATE_NORMAL) {
    reason = "正常";
  } else {
    reason = "正在评估";
  }

  publishStatus(state_, score, cov_xy_, jump, valid, reason);
}

void LocGuard::publishStatus(
  uint8_t state, float score, float cov, float jump,
  uint16_t valid_beams, const std::string & reason)
{
  Status msg;
  msg.header.stamp = now();
  msg.header.frame_id = map_frame_;
  msg.state = state;
  msg.score = score;
  msg.cov_xy = cov;
  msg.jump = jump;
  msg.valid_beams = valid_beams;
  msg.reason = reason;
  status_pub_->publish(msg);

  if (state != last_logged_state_) {
    last_logged_state_ = state;
    const char * names[] = {"NORMAL", "DEGRADED", "LOST", "UNKNOWN"};
    const char * name = (state < 4) ? names[state] : "?";
    RCLCPP_WARN(
      get_logger(), "定位状态 -> %s  (score=%.2f jump=%.2f cov=%.2f) %s",
      name, score, jump, cov, reason.c_str());
  }
}

}  // namespace sentinel_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentinel_localization::LocGuard>());
  rclcpp::shutdown();
  return 0;
}
