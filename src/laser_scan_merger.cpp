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
 * @file laser_scan_merger.cpp
 * @author Bruce Chan Jian Le (jianle001@e.ntu.edu.sg)
 * @brief Laser scan merger (up to 9 laser scans)
 * @version 1.0.0
 * @date 2025-05-29
 *
 */
#include "laser_scan_merger/laser_scan_merger.hpp"

#include <pcl_conversions/pcl_conversions.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <type_traits>

#include "message_filters/sync_policies/approximate_time.hpp"
#include "message_filters/synchronizer.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

namespace util {
namespace {
using ScanPtrT = LaserScanMerger::laserScanCBMsgPtrT;

/// @brief Maps every index of a parameter pack to the same type T
template <std::size_t, typename T>
using IndexedT = T;

/// @brief Collect a synchronized scan
void collectScan(std::vector<ScanPtrT>& scans, const ScanPtrT& scan) {
  scans.push_back(scan);
}

/// @brief Skip the message_filters::NullType padding that Humble and Jazzy
/// pass for unused synchronizer slots (Kilted and newer pass only real scans)
template <typename NullPtrT>
void collectScan(std::vector<ScanPtrT>&, const NullPtrT&) {}

/// @brief Create a message_filters subscriber with the QoS overload when the
/// distro provides it (Kilted and newer), else with the rmw profile overload
/// (Humble and Jazzy). Lyrical removed the rmw profile overload.
template <typename SubscriberT, typename NodeT>
std::shared_ptr<SubscriberT> makeSubscriber(NodeT* node,
                                            const std::string& topic,
                                            const rclcpp::QoS& qos) {
  if constexpr (std::is_constructible_v<SubscriberT, NodeT*, const std::string&,
                                        const rclcpp::QoS&>) {
    return std::make_shared<SubscriberT>(node, topic, qos);
  } else {
    return std::make_shared<SubscriberT>(node, topic,
                                         qos.get_rmw_qos_profile());
  }
}
}  // namespace

LaserScanMerger::LaserScanMerger(const rclcpp::NodeOptions& opts)
    : rclcpp::Node{"component_laser_scan_merger", opts},
      qos_prof_{5},
      debug_{false},
      first_callback_{true},
      moving_frames_{false},
      queue_size_{10} {
  // Load ROS params
  if (!loadROSParams()) {
    RCLCPP_ERROR_STREAM(get_logger(), get_name()
                                          << ": invalid parameters, laser scan "
                                             "merger is not started.");
    return;
  }
  // Start merger
  start();

  RCLCPP_INFO_STREAM(get_logger(), get_name()
                                       << ": Started laser scan merger node.");
}

bool LaserScanMerger::loadROSParams() {
  // Declare params
  declare_parameter("scan_topics", std::vector<std::string>{});
  declare_parameter("scan_policies", std::vector<int64_t>{});
  declare_parameter("merged_frame_id", "base_link");
  declare_parameter("output_topic", "");
  declare_parameter("debug", false);
  declare_parameter("moving_frames", false);
  declare_parameter("queue_size", 20);
  declare_parameter("angle_min", -M_PI);
  declare_parameter("angle_max", M_PI);
  declare_parameter("angle_increment", M_PI / 180.0);  // 1 degree
  declare_parameter("range_min", 0.1);
  declare_parameter("range_max", std::numeric_limits<double>::max());
  declare_parameter("inf_epsilon", 1.0);
  declare_parameter("use_inf", true);
  declare_parameter("scan_time", 1.0 / 30.0);
  declare_parameter("min_height", std::numeric_limits<double>::lowest());
  declare_parameter("max_height", std::numeric_limits<double>::max());
  declare_parameter("tolerance", 0.01);

  // Obtain params value
  get_parameter("scan_topics", scan_topics_);
  get_parameter("scan_policies", scan_policies_);
  get_parameter("merged_frame_id", merged_frame_id_);
  get_parameter("output_topic", output_topic_);
  get_parameter("debug", debug_);
  get_parameter("moving_frames", moving_frames_);
  get_parameter("queue_size", queue_size_);
  get_parameter("angle_min", ang_min_);
  get_parameter("angle_max", ang_max_);
  get_parameter("angle_increment", ang_increment_);
  get_parameter("range_min", range_min_);
  get_parameter("range_max", range_max_);
  get_parameter("inf_epsilon", inf_eps_);
  get_parameter("use_inf", use_inf_);
  get_parameter("scan_time", scan_time_);
  get_parameter("min_height", min_height_);
  get_parameter("max_height", max_height_);
  get_parameter("tolerance", tolerance_);

  if (debug_) {
    std::string topics;
    for (const auto& topic : scan_topics_) {
      if (!topics.empty()) {
        topics += ", ";
      }
      topics += topic;
    }

    RCLCPP_INFO_STREAM(get_logger(),
                       " (" << __func__ << ") Laser scan topics: " << topics);

    RCLCPP_INFO_STREAM(get_logger(), " (" << __func__
                                          << ") Laser scans are moving frame: "
                                          << moving_frames_);
  }

  // Sanity check
  if (output_topic_.empty()) {
    if (debug_)
      RCLCPP_INFO_STREAM(
          get_logger(), " ("
                            << __func__
                            << ") Merged scan output topic is empty, "
                               "it will be set to default name (merged_scan).");
    output_topic_ = "merged_scan";
  }

  if (scan_topics_.size() > kMaxScans) {
    RCLCPP_ERROR_STREAM(
        get_logger(),
        " (" << __func__
             << ") currently only support merging up to 9 laser scans.");
    return false;
  } else if (scan_topics_.size() < 2) {
    RCLCPP_ERROR_STREAM(
        get_logger(), " (" << __func__ << ") input scan topic is less than 2.");
    return false;
  }

  if (!(ang_increment_ > 0.0) || !(ang_max_ > ang_min_)) {
    RCLCPP_ERROR_STREAM(get_logger(),
                        " (" << __func__
                             << ") angle_increment must be positive and "
                                "angle_max must be greater than angle_min.");
    return false;
  }

  if (scan_policies_.size() < scan_topics_.size()) {
    // Auto fill if not filled
    RCLCPP_WARN_STREAM(
        get_logger(),
        " (" << __func__
             << ") policies and topics size mismatch or not found... "
                "auto filling QoS reliable...");
    scan_policies_.resize(scan_topics_.size(), 0);
  } else if (scan_policies_.size() > scan_topics_.size()) {
    RCLCPP_WARN_STREAM(
        get_logger(),
        " (" << __func__
             << ") policies > topics size, ignoring additional policies.");
  }

  // Create indexes
  indexes_.resize(scan_topics_.size());
  std::iota(indexes_.begin(), indexes_.end(), 0);
  return true;
}

void LaserScanMerger::unloadROSParams() {
  undeclare_parameter("scan_topics");
  undeclare_parameter("scan_policies");
  undeclare_parameter("merged_frame_id");
  undeclare_parameter("output_topic");
  undeclare_parameter("debug");
  undeclare_parameter("moving_frames");
  undeclare_parameter("queue_size");
  undeclare_parameter("angle_min");
  undeclare_parameter("angle_max");
  undeclare_parameter("angle_increment");
  undeclare_parameter("range_min");
  undeclare_parameter("range_max");
  undeclare_parameter("inf_epsilon");
  undeclare_parameter("use_inf");
  undeclare_parameter("scan_time");
  undeclare_parameter("min_height");
  undeclare_parameter("max_height");
  undeclare_parameter("tolerance");
}

void LaserScanMerger::laserScanMergerCB(
    const std::vector<laserScanCBMsgPtrT>& msgs) {
  // Only execute when there is at least one subscriber
  if (merged_pub_->get_subscription_count() == 0) {
    RCLCPP_WARN_STREAM_ONCE(get_logger(),
                            " (" << __func__
                                 << "): merged scan will only be published "
                                    "when there is at least one subscriber.");
    return;
  }

  sensor_msgs::msg::PointCloud2::SharedPtr cloud_sources[kMaxScans];
  merged_cloud_ = std::make_shared<pointCloudT>();

  if (first_callback_ || moving_frames_) {
    // Clean list for retry
    transforms_.clear();
    const auto timeout = rclcpp::Duration::from_seconds(tolerance_);
    try {
      std::for_each(indexes_.begin(), indexes_.end(), [&, this](auto& index) {
        if (buffer_->canTransform(merged_frame_id_,
                                  msgs[index]->header.frame_id, rclcpp::Time(0),
                                  timeout)) {
          transforms_.emplace_back(buffer_->lookupTransform(
              merged_frame_id_, msgs[index]->header.frame_id, rclcpp::Time(0),
              timeout));
        }
      });
    } catch (const tf2::TransformException& e) {
      RCLCPP_ERROR_STREAM(get_logger(),
                          " (" << __func__
                               << ") caught tf2 transformException while "
                                  "performing first transformation: "
                               << e.what());
      return;  // Retry
    }

    if (scan_topics_.size() == transforms_.size()) {
      first_callback_ = false;
    } else {
      return;  // Retry
    }
  }

  // Convert and merge scans
  try {
    std::for_each(indexes_.begin(), indexes_.end(), [&, this](auto& index) {
      // Init cloud place holder
      cloud_sources[index] = std::make_shared<sensor_msgs::msg::PointCloud2>();
      // Scan -> cloud
      projection_.projectLaser(*msgs[index], *cloud_sources[index]);
      // transform cloud
      tf2::doTransform(*cloud_sources[index], *cloud_sources[index],
                       transforms_[index]);
    });
  } catch (const tf2::TransformException& e) {
    RCLCPP_ERROR_STREAM(
        get_logger(),
        " (" << __func__
             << ") caught tf2 transformException while transformation scans: "
             << e.what());
    return;  // Retry
  }

  // Consolidate the clouds
  std::for_each(indexes_.begin(), indexes_.end(), [&, this](auto& index) {
    pointCloudT cloud;
    pcl::fromROSMsg(*cloud_sources[index], cloud);
    *merged_cloud_ += cloud;
  });

  // Convert merged cloud to merged scan
  auto scan_msg = std::make_unique<sensor_msgs::msg::LaserScan>();
  scan_msg->header = msgs.front()->header;
  scan_msg->header.frame_id = merged_frame_id_;

  scan_msg->angle_min = ang_min_;
  scan_msg->angle_max = ang_max_;
  scan_msg->angle_increment = ang_increment_;
  scan_msg->time_increment = 0.0;
  scan_msg->scan_time = scan_time_;
  scan_msg->range_min = range_min_;
  scan_msg->range_max = range_max_;

  // determine amount of rays to create
  uint32_t ranges_size = std::ceil((scan_msg->angle_max - scan_msg->angle_min) /
                                   scan_msg->angle_increment);

  // determine if laserscan rays with no obstacle data will evaluate to infinity
  // or max_range
  if (use_inf_) {
    scan_msg->ranges.assign(ranges_size,
                            std::numeric_limits<double>::infinity());
  } else {
    scan_msg->ranges.assign(ranges_size, scan_msg->range_max + inf_eps_);
  }

  // Iterate through pointcloud
  for (const auto& point : merged_cloud_->points) {
    if (std::isnan(point.x) || std::isnan(point.y) || std::isnan(point.z)) {
      RCLCPP_DEBUG(get_logger(), "rejected for nan in point(%f, %f, %f)\n",
                   point.x, point.y, point.z);
      continue;
    }

    if (point.z > max_height_ || point.z < min_height_) {
      RCLCPP_DEBUG(get_logger(),
                   "rejected for height %f not in range (%f, %f)\n", point.z,
                   min_height_, max_height_);
      continue;
    }

    double range = std::hypot(point.x, point.y);
    if (range < range_min_) {
      RCLCPP_DEBUG(get_logger(),
                   "rejected for range %f below minimum value %f. Point: "
                   "(%f, %f, %f)",
                   range, range_min_, point.x, point.y, point.z);
      continue;
    }
    if (range > range_max_) {
      RCLCPP_DEBUG(get_logger(),
                   "rejected for range %f above maximum value %f. Point: "
                   "(%f, %f, %f)",
                   range, range_max_, point.x, point.y, point.z);
      continue;
    }

    double angle = std::atan2(point.y, point.x);
    if (angle < scan_msg->angle_min || angle > scan_msg->angle_max) {
      RCLCPP_DEBUG(get_logger(),
                   "rejected for angle %f not in range (%f, %f)\n", angle,
                   scan_msg->angle_min, scan_msg->angle_max);
      continue;
    }

    // overwrite range at laserscan ray if new range is smaller
    const auto index = static_cast<std::size_t>((angle - scan_msg->angle_min) /
                                                scan_msg->angle_increment);
    if (index >= scan_msg->ranges.size()) {
      // angle == angle_max lands one past the last ray when the field of view
      // is an exact multiple of angle_increment
      continue;
    }
    if (range < scan_msg->ranges[index]) {
      scan_msg->ranges[index] = range;
    }
  }

  merged_pub_->publish(std::move(scan_msg));
}

// Initialize sync
template <std::size_t... Is>
void LaserScanMerger::initLaserSync(std::index_sequence<Is...>) {
  using PolicyT = message_filters::sync_policies::ApproximateTime<
      IndexedT<Is, laserScanMsgT>...>;
  using SyncT = message_filters::Synchronizer<PolicyT>;

  auto sync = std::make_shared<SyncT>(PolicyT(queue_size_), *scan_subs_[Is]...);
  // Humble and Jazzy invoke the callback with 9 arguments (unused slots are
  // NullType), Kilted and newer with exactly one argument per scan.
  sync->registerCallback([this](const auto&... msgs) {
    std::vector<laserScanCBMsgPtrT> scans;
    scans.reserve(sizeof...(msgs));
    (collectScan(scans, msgs), ...);
    laserScanMergerCB(scans);
  });
  scan_sync_ = std::move(sync);
}

void LaserScanMerger::start() {
  // Only spin up the TF listener thread once the configuration is valid
  buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);

  // Initialize merged laser scan
  merged_cloud_ = std::make_shared<pointCloudT>();

  std::for_each(indexes_.begin(), indexes_.end(), [this](auto& index) {
    if (scan_policies_[index] == 0) {
      // reliable
      qos_prof_.reliable();
    } else {
      // best effort
      qos_prof_.best_effort();
    }

    // Create subscriber for each given scan topic
    scan_subs_.emplace_back(
        makeSubscriber<message_filters::Subscriber<laserScanMsgT>>(
            this, scan_topics_[index], qos_prof_));
  });

  // Initialize merged publisher
  merged_pub_ = create_publisher<sensor_msgs::msg::LaserScan>(output_topic_, 1);
  // Prepare local transformation list
  transforms_.reserve(scan_topics_.size());

  switch (scan_subs_.size()) {
    case 2:
      initLaserSync(std::make_index_sequence<2>{});
      break;

    case 3:
      initLaserSync(std::make_index_sequence<3>{});
      break;

    case 4:
      initLaserSync(std::make_index_sequence<4>{});
      break;

    case 5:
      initLaserSync(std::make_index_sequence<5>{});
      break;

    case 6:
      initLaserSync(std::make_index_sequence<6>{});
      break;

    case 7:
      initLaserSync(std::make_index_sequence<7>{});
      break;

    case 8:
      initLaserSync(std::make_index_sequence<8>{});
      break;

    case 9:
      initLaserSync(std::make_index_sequence<9>{});
      break;

    default:
      RCLCPP_ERROR_STREAM(get_logger(),
                          "(" << __func__ << ") Failed to init scan sync.");
      return;
  }
}
}  // namespace util

RCLCPP_COMPONENTS_REGISTER_NODE(util::LaserScanMerger)
