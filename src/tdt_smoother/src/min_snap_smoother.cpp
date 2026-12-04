#include "tdt_smoother/min_snap_smoother.hpp"

#include <algorithm>
#include <cmath>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace tdt_smoother
{

namespace
{
template<typename T>
T declareOrGet(
  const rclcpp_lifecycle::LifecycleNode::SharedPtr & node,
  const std::string & full_name,
  const T & default_value)
{
  if (node->has_parameter(full_name)) {
    return node->get_parameter(full_name).get_value<T>();
  }
  return node->declare_parameter<T>(full_name, default_value);
}

double yawFromQuaternion(double x, double y, double z, double w)
{
  return std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
}
}  // namespace

// ---------------------------------------------------------------- configure

void MinSnapSmoother::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name,
  std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
  std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> /*footprint_sub*/)
{
  node_ = parent;
  auto node = parent.lock();
  if (!node) {
    throw std::runtime_error("MinSnapSmoother: 生命周期节点已失效");
  }
  logger_ = node->get_logger();
  name_ = name;
  costmap_sub_ = costmap_sub;
  (void)tf;

  order_ = static_cast<int>(declareOrGet<int64_t>(node, name_ + ".order", 6));
  max_dx_ = static_cast<int>(declareOrGet<int64_t>(node, name_ + ".max_dx", 3));
  max_speed_ = static_cast<float>(declareOrGet<double>(node, name_ + ".max_speed", 2.0));
  max_acc_ = static_cast<float>(declareOrGet<double>(node, name_ + ".max_acc", 2.5));
  corridor_range_ = static_cast<float>(
    declareOrGet<double>(node, name_ + ".corridor_range", 2.5));
  corridor_shrink_ = static_cast<float>(
    declareOrGet<double>(node, name_ + ".corridor_shrink", 0.0));
  collision_iter_ = static_cast<int>(
    declareOrGet<int64_t>(node, name_ + ".collision_iter", 4));
  time_limit_ = declareOrGet<double>(node, name_ + ".time_limit", 0.1);
  simplify_tolerance_ = static_cast<float>(
    declareOrGet<double>(node, name_ + ".simplify_tolerance", 0.1));
  min_points_ = static_cast<int>(declareOrGet<int64_t>(node, name_ + ".min_points", 3));
  obstacle_cost_threshold_ = static_cast<int>(
    declareOrGet<int64_t>(node, name_ + ".obstacle_cost_threshold", 253));
  const std::string odom_topic = declareOrGet<std::string>(
    node, name_ + ".odom_topic", std::string("/odom"));

  ms_.setOrder(order_);
  ms_.setMaxDx(max_dx_);
  ms_.setTL(time_limit_);   // 注意: setDt() 在原作者实现里是死参数, 不要调

  odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic, rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::SharedPtr msg) {odomCallback(msg);});

  RCLCPP_INFO(
    logger_,
    "MinSnapSmoother[%s] 就绪: order=%d max_dx=%d vmax=%.2f amax=%.2f "
    "corridor=%.2f iter=%d odom=%s",
    name_.c_str(), order_, max_dx_, max_speed_, max_acc_,
    corridor_range_, collision_iter_, odom_topic.c_str());
}

void MinSnapSmoother::cleanup()
{
  odom_sub_.reset();
  map_ready_ = false;
}

void MinSnapSmoother::activate()
{
  enabled_ = true;
}

void MinSnapSmoother::deactivate()
{
  enabled_ = false;
}

// -------------------------------------------------------------------- odom

void MinSnapSmoother::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(odom_mutex_);
  last_odom_ = msg;
}

// -------------------------------------------------------------------- map

bool MinSnapSmoother::refreshMap(const nav2_costmap_2d::Costmap2D & costmap)
{
  const unsigned int sx = costmap.getSizeInCellsX();
  const unsigned int sy = costmap.getSizeInCellsY();
  const double res = costmap.getResolution();
  if (sx == 0 || sy == 0 || res <= 0.0) {
    RCLCPP_WARN_THROTTLE(logger_, clock_, 2000,
                         "MinSnapSmoother: costmap 为空, 跳过平滑");
    return false;
  }

  const bool geometry_changed =
    !map_ready_ || sx != map_size_x_ || sy != map_size_y_ ||
    std::abs(res - map_resolution_) > 1e-9;

  if (geometry_changed) {
    map_mat_ = cv::Mat(static_cast<int>(sy), static_cast<int>(sx), CV_8UC1);
    map_size_x_ = sx;
    map_size_y_ = sy;
    map_resolution_ = res;
    map_ready_ = true;
  }
  map_origin_x_ = costmap.getOriginX();
  map_origin_y_ = costmap.getOriginY();

  const unsigned char * src = costmap.getCharMap();
  if (src == nullptr) {
    return false;
  }
  const int thr = obstacle_cost_threshold_;
  unsigned char * dst = map_mat_.data;
  const size_t n = static_cast<size_t>(sx) * static_cast<size_t>(sy);
  for (size_t i = 0; i < n; ++i) {
    dst[i] = (src[i] >= thr) ? static_cast<unsigned char>(0)
                             : static_cast<unsigned char>(255);
  }

  // origin 传 0: 路径点已经平移到局部系, 这样能绕开 SfcSquare 内部 origin 符号不一致的问题
  ms_.setMap(map_mat_, static_cast<float>(res), 0.f, 0.f);
  return true;
}

// ------------------------------------------------------------------- rdp

void MinSnapSmoother::rdp(
  const std::vector<Eigen::Vector2f> & pts,
  int i0, int i1,
  std::vector<int> & out) const
{
  if (i1 <= i0 + 1) {
    out.push_back(i1);
    return;
  }

  const Eigen::Vector2f & a = pts[i0];
  const Eigen::Vector2f & b = pts[i1];
  const Eigen::Vector2f ab = b - a;
  const float ab2 = ab.squaredNorm();

  float max_d = -1.f;
  int max_i = i0;
  for (int i = i0 + 1; i < i1; ++i) {
    float d;
    if (ab2 < 1e-12f) {
      d = (pts[i] - a).norm();
    } else {
      float t = (pts[i] - a).dot(ab) / ab2;
      t = std::max(0.f, std::min(1.f, t));
      d = (pts[i] - (a + t * ab)).norm();
    }
    if (d > max_d) {
      max_d = d;
      max_i = i;
    }
  }

  // 压点的时候顺便查一次碰撞: 就算点很直, 只要这条弦穿墙也必须拆开
  const bool blocked = ms_.lineInObsticle(a, b);

  if (max_d > simplify_tolerance_ || blocked) {
    if (blocked && max_d <= simplify_tolerance_) {
      max_i = (i0 + i1) / 2;          // 共线但穿墙, 取中点拆开
    }
    if (max_i <= i0 || max_i >= i1) {
      out.push_back(i1);
      return;
    }
    rdp(pts, i0, max_i, out);
    rdp(pts, max_i, i1, out);
  } else {
    out.push_back(i1);
  }
}

std::vector<Eigen::Vector2f> MinSnapSmoother::simplifyPath(
  const std::vector<Eigen::Vector2f> & pts) const
{
  std::vector<Eigen::Vector2f> out;
  if (pts.size() < 2) {
    return out;
  }
  std::vector<int> keep;
  keep.reserve(pts.size());
  keep.push_back(0);
  rdp(pts, 0, static_cast<int>(pts.size()) - 1, keep);

  out.reserve(keep.size());
  for (int idx : keep) {
    out.push_back(pts[static_cast<size_t>(idx)]);
  }
  return out;
}

// ------------------------------------------------------------------ smooth

bool MinSnapSmoother::smooth(
  nav_msgs::msg::Path & path,
  const rclcpp::Duration & /*max_time*/)
{
  if (!enabled_) {
    return true;
  }
  if (path.poses.size() < 3) {
    return true;   // 太短, 原样返回
  }

  auto costmap = costmap_sub_->getCostmap();
  if (!costmap) {
    return true;
  }
  if (!refreshMap(*costmap)) {
    return true;
  }

  // 记下原来终点的朝向, 最后要还原
  double goal_yaw = 0.0;
  {
    const auto & q = path.poses.back().pose.orientation;
    goal_yaw = yawFromQuaternion(q.x, q.y, q.z, q.w);
  }

  // 世界坐标 -> 局部坐标 (减去 costmap 原点)
  std::vector<Eigen::Vector2f> local;
  local.reserve(path.poses.size());
  for (const auto & ps : path.poses) {
    local.emplace_back(
      static_cast<float>(ps.pose.position.x - map_origin_x_),
      static_cast<float>(ps.pose.position.y - map_origin_y_));
  }

  const auto simp = simplifyPath(local);
  if (simp.size() < static_cast<size_t>(min_points_)) {
    return true;
  }

  // 当前速度 (odom 给的是车体系, 转到世界系)
  Eigen::Vector2f init_vel{0.f, 0.f};
  {
    std::lock_guard<std::mutex> lock(odom_mutex_);
    if (last_odom_) {
      const auto & q = last_odom_->pose.pose.orientation;
      const double yaw = yawFromQuaternion(q.x, q.y, q.z, q.w);
      const double vx = last_odom_->twist.twist.linear.x;
      const double vy = last_odom_->twist.twist.linear.y;
      init_vel.x() = static_cast<float>(std::cos(yaw) * vx - std::sin(yaw) * vy);
      init_vel.y() = static_cast<float>(std::sin(yaw) * vx + std::cos(yaw) * vy);
    }
  }

  MinimumSnap::SolveInput in;
  in.setPath(simp);
  in.setInitVel(init_vel);
  in.setMaxSpeed(max_speed_);
  in.setMaxAcc(max_acc_);
  in.setMaxCorridorRange(corridor_range_);
  in.setCorridorShrink(corridor_shrink_);
  in.setCollisionCheckIter(collision_iter_);
  in.setBackend(MinimumSnap::Backend::OSQPCorridor);

  const auto out = ms_.solve(in);
  if (!out.success || out.path.size() < 2) {
    // 平滑失败不要返回 false —— 那会触发 Nav2 的恢复行为。
    // 保持原路径继续跑, 比停车好。
    RCLCPP_WARN_THROTTLE(
      logger_, clock_, 2000,
      "MinSnapSmoother: 优化失败(success=%d), 保留原始路径", static_cast<int>(out.success));
    return true;
  }

  const size_t n = out.path.size();
  std::vector<geometry_msgs::msg::PoseStamped> poses;
  poses.reserve(n);
  double last_yaw = goal_yaw;
  for (size_t i = 0; i < n; ++i) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = path.header;
    ps.pose.position.x = static_cast<double>(out.path[i].x()) + map_origin_x_;
    ps.pose.position.y = static_cast<double>(out.path[i].y()) + map_origin_y_;
    ps.pose.position.z = 0.0;

    double yaw = last_yaw;
    if (i + 1 < n) {
      const Eigen::Vector2f d = out.path[i + 1] - out.path[i];
      if (d.norm() > 1e-6f) {
        yaw = static_cast<double>(std::atan2(d.y(), d.x()));
      }
    } else {
      yaw = goal_yaw;                 // 终点朝向必须保留, 否则 RotateToGoal 会乱转
    }
    last_yaw = yaw;

    ps.pose.orientation.x = 0.0;
    ps.pose.orientation.y = 0.0;
    ps.pose.orientation.z = std::sin(yaw * 0.5);
    ps.pose.orientation.w = std::cos(yaw * 0.5);
    poses.push_back(std::move(ps));
  }

  path.poses.swap(poses);

  RCLCPP_DEBUG(
    logger_, "MinSnapSmoother: %zu -> %zu -> %zu 点",
    local.size(), simp.size(), path.poses.size());
  return true;
}

}  // namespace tdt_smoother

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(tdt_smoother::MinSnapSmoother, nav2_core::Smoother)
