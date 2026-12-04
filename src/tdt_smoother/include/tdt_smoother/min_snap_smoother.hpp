#ifndef TDT_SMOOTHER__MIN_SNAP_SMOOTHER_HPP_
#define TDT_SMOOTHER__MIN_SNAP_SMOOTHER_HPP_

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include <nav2_core/smoother.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_costmap_2d/costmap_subscriber.hpp>
#include <nav2_costmap_2d/footprint_subscriber.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <tf2_ros/buffer.h>

#include "tdt_nav/minimumSnap.hpp"

namespace tdt_smoother
{

/**
 * @brief 把 MinimumSnap 包成 nav2_core::Smoother 插件。
 *
 * 数据流:
 *   planner 输出的折线 Path  ->  RDP 压点  ->  Min-Snap 优化  ->  光滑 Path
 *
 * 坐标处理:
 *   SfcSquare 内部对 originPos 的符号使用不一致 (isOutside 用减, valueAt/_getBound 用加),
 *   所以这里统一把路径点平移到 "以 costmap 左下角为原点" 的局部坐标系后再交给 Min-Snap,
 *   并把 setMap 的 origin 传 0, 从根上绕开那个坑。出参再平移回去。
 */
class MinSnapSmoother : public nav2_core::Smoother
{
public:
  MinSnapSmoother() = default;
  ~MinSnapSmoother() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub,
    std::shared_ptr<nav2_costmap_2d::FootprintSubscriber> footprint_sub) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;

  bool smooth(
    nav_msgs::msg::Path & path,
    const rclcpp::Duration & max_time) override;

private:
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

  /// 把 costmap 转成 SfcSquare 要的 "0 = 障碍, 255 = 可走" 单通道图
  bool refreshMap(const nav2_costmap_2d::Costmap2D & costmap);

  /// 道格拉斯-普克压点, 压点过程中顺便做碰撞检查
  void rdp(
    const std::vector<Eigen::Vector2f> & pts,
    int i0, int i1,
    std::vector<int> & out) const;

  std::vector<Eigen::Vector2f> simplifyPath(const std::vector<Eigen::Vector2f> & pts) const;

  // ---------- ROS ----------
  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("MinSnapSmoother")};
  rclcpp::Clock clock_{RCL_STEADY_TIME};
  std::string name_;
  std::shared_ptr<nav2_costmap_2d::CostmapSubscriber> costmap_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;

  std::mutex odom_mutex_;
  nav_msgs::msg::Odometry::SharedPtr last_odom_;

  // ---------- 算法 ----------
  MinimumSnap ms_;

  // ---------- 参数 ----------
  int order_{6};
  int max_dx_{3};
  float max_speed_{2.0f};
  float max_acc_{2.5f};
  float corridor_range_{2.5f};
  float corridor_shrink_{0.0f};
  int collision_iter_{4};
  double time_limit_{0.1};
  float simplify_tolerance_{0.1f};
  int min_points_{3};
  int obstacle_cost_threshold_{253};   // >= 该值视为障碍 (253=内切膨胀, 254=致命)
  bool enabled_{true};

  // ---------- 地图缓存 ----------
  bool map_ready_{false};
  unsigned int map_size_x_{0};
  unsigned int map_size_y_{0};
  double map_resolution_{0.0};
  double map_origin_x_{0.0};
  double map_origin_y_{0.0};
  cv::Mat map_mat_;
};

}  // namespace tdt_smoother

#endif  // TDT_SMOOTHER__MIN_SNAP_SMOOTHER_HPP_
