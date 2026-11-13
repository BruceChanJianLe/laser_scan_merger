// Copyright 2025 Bruce Chan Jian Le
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/**
 * @file laser_scan_merger.hpp
 * @author Bruce Chan Jian Le (jianle001@e.ntu.edu.sg)
 * @brief Laser scan merger (up to 9 laser scans)
 * @version 1.0.0
 * @date 2025-05-29
 *
 */
#ifndef LASER_SCAN_MERGER__LASER_SCAN_MERGER_HPP_
#define LASER_SCAN_MERGER__LASER_SCAN_MERGER_HPP_

// PCL
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

// STL
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// ROS2
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "laser_geometry/laser_geometry.hpp"
#include "message_filters/subscriber.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"

namespace util {
class LaserScanMerger : public rclcpp::Node {
 public:
  // Only x, y and z are used, so scans without intensities convert cleanly
  typedef pcl::PointXYZ PointT;
  typedef pcl::PointCloud<PointT> pointCloudT;
  typedef sensor_msgs::msg::LaserScan laserScanMsgT;
  typedef sensor_msgs::msg::LaserScan::ConstSharedPtr laserScanCBMsgPtrT;

  /// @brief Maximum number of laser scans that can be merged
  static constexpr std::size_t kMaxScans = 9;

  /**
   * \brief Construct a new laser scan merger object
   *
   * \param options ros2 node options
   */
  explicit LaserScanMerger(const rclcpp::NodeOptions& opt);
  ~LaserScanMerger() = default;

 private:
  std::vector<std::shared_ptr<message_filters::Subscriber<laserScanMsgT>>>
      scan_subs_;
  /// @brief Type-erased message_filters::Synchronizer for the configured
  /// number of scans (the synchronizer type depends on that number)
  std::shared_ptr<void> scan_sync_;

  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Publisher<laserScanMsgT>::SharedPtr merged_pub_;
  rclcpp::QoS qos_prof_;
  std::vector<geometry_msgs::msg::TransformStamped> transforms_;
  std::shared_ptr<pointCloudT> merged_cloud_;
  std::vector<std::size_t> indexes_;
  laser_geometry::LaserProjection projection_;

  // Params
  std::vector<std::string> scan_topics_;
  std::vector<int64_t> scan_policies_;
  std::string merged_frame_id_;
  std::string output_topic_;
  bool debug_, first_callback_, moving_frames_, use_inf_;
  int queue_size_;
  double ang_min_;
  double ang_max_;
  double ang_increment_;
  double range_min_;
  double range_max_;
  double inf_eps_;
  double scan_time_;
  double min_height_;
  double max_height_;
  double tolerance_;

  /// @brief Declare parameters
  /// @return true if the parameters describe a valid merger configuration
  bool loadROSParams();

  /// @brief Undeclare parameters
  void unloadROSParams();

  /// @brief Laser Scan Merger Callback
  void laserScanMergerCB(const std::vector<laserScanCBMsgPtrT>& msgs);

  /// @brief Create the approximate time synchronizer for sizeof...(Is) scans
  template <std::size_t... Is>
  void initLaserSync(std::index_sequence<Is...>);

  /// @brief Start the merging
  void start();
};
}  // namespace util

#endif  // LASER_SCAN_MERGER__LASER_SCAN_MERGER_HPP_
