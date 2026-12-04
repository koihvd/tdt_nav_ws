#ifndef SENTINEL_LOCALIZATION__LOC_GUARD_HPP_
#define SENTINEL_LOCALIZATION__LOC_GUARD_HPP_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "sentinel_interfaces/msg/localization_status.hpp"

namespace sentinel_localization
{

/// 平面上的一次刚体变换 (x, y, yaw)
struct SE2
{
  double x{0.0};
  double y{0.0};
  double th{0.0};
};

/**
 * @brief 定位可信度监控。
 *
 * 输入: /scan(激光), /map(栅格地图), TF(map->base, odom->base), /amcl_pose(取协方差)
 * 输出: /localization/status
 *
 * 三个指标:
 *   1. score  激光束端点附近有没有障碍。位姿漂了 -> 激光打进空地 -> score 掉。
 *   2. jump   map->base 的增量 和 odom->base 的增量 的差。AMCL 突然大范围校正
 *             (比如跳到镜像位置) 时, 这个值会很大。这是唯一能抓到"对称场地跳变"的指标。
 *   3. cov    /amcl_pose 的位置协方差。粒子散开时变大。
 *
 * 注意: score 抓不到镜像跳变 (镜像位置的激光照样贴着墙), 所以 jump 是主力。
 */
class LocGuard : public rclcpp::Node
{
public:
  explicit LocGuard(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void onMap(const nav_msgs::msg::OccupancyGrid::SharedPtr msg);
  void onAmclPose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void tick();

  float computeScore(
    const sensor_msgs::msg::LaserScan & scan,
    const SE2 & map_base,
    uint16_t & valid_beams) const;

  /// 地图更新时算一次"到最近障碍的距离场", 单位米, 上限 max_dist_
  void buildDistanceField();

  void publishStatus(
    uint8_t state, float score, float cov, float jump,
    uint16_t valid_beams, const std::string & reason);

  // ---- TF ----
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;

  // ---- 通信 ----
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<sentinel_interfaces::msg::LocalizationStatus>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  sensor_msgs::msg::LaserScan::SharedPtr scan_;
  // 激光"到达"时刻。不能用 header.stamp 判超时 —— 雷达时钟和主机时钟有 1.3~1.5s 偏差，
  // 拿消息戳比 now() 会导致每帧都被判成超时。
  rclcpp::Time last_scan_rx_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::OccupancyGrid::SharedPtr map_;
  std::vector<float> dist_;   // 距离场, 米

  // ---- 参数 ----
  std::string map_frame_{"map"};
  std::string odom_frame_{"odom"};
  std::string base_frame_{"base_link"};
  double max_dist_{1.0};
  double score_lost_{0.35};
  double score_ok_{0.55};
  double jump_lost_{0.80};
  double jump_warn_{0.30};
  double cov_warn_{0.25};
  int min_valid_beams_{30};
  double scan_timeout_{1.0};
  int bad_to_degrade_{2};
  int bad_to_lost_{4};
  int good_to_recover_{10};

  float cov_xy_{-1.f};
  // 上次收到 /amcl_pose 的时刻。AMCL 静止时不重发，协方差会一直停在
  // 上一次的值（比如手动置位时注入的 0.09），拿它判"不信任"会误报。
  rclcpp::Time last_pose_rx_{0, 0, RCL_ROS_TIME};

  // ---- 迟滞计数 ----
  int bad_count_{0};
  int good_count_{0};
  uint8_t state_{sentinel_interfaces::msg::LocalizationStatus::STATE_UNKNOWN};
  uint8_t last_logged_state_{255};

  // ---- 上一帧位姿, 用来算增量 ----
  bool has_prev_{false};
  SE2 prev_map_base_{};
  SE2 prev_odom_base_{};
};

}  // namespace sentinel_localization

#endif  // SENTINEL_LOCALIZATION__LOC_GUARD_HPP_
