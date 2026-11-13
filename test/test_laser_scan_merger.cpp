// Copyright 2026 Bruce Chan Jian Le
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

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "laser_scan_merger/laser_scan_merger.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

using namespace std::chrono_literals;
using sensor_msgs::msg::LaserScan;

class LaserScanMergerTest : public ::testing::Test {
 protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }

  static rclcpp::NodeOptions mergerOptions(
      const std::vector<std::string>& topics, const std::string& output) {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"scan_topics", topics},
        {"merged_frame_id", "base_link"},
        {"output_topic", output},
        {"range_max", 100.0},
        {"debug", true},
    });
    return options;
  }

  static geometry_msgs::msg::TransformStamped transform(
      const rclcpp::Time& stamp, const std::string& child, double yaw) {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = "base_link";
    tf.child_frame_id = child;
    tf.transform.rotation.z = std::sin(yaw / 2.0);
    tf.transform.rotation.w = std::cos(yaw / 2.0);
    return tf;
  }

  static LaserScan singleRayScan(const rclcpp::Time& stamp,
                                 const std::string& frame, float range) {
    LaserScan scan;
    scan.header.stamp = stamp;
    scan.header.frame_id = frame;
    scan.angle_min = 0.0F;
    scan.angle_max = 0.0F;
    scan.angle_increment = 0.01F;
    scan.range_min = 0.05F;
    scan.range_max = 10.0F;
    scan.ranges = {range};
    return scan;
  }
};

TEST_F(LaserScanMergerTest, MergesScansIntoTargetFrame) {
  auto merger = std::make_shared<util::LaserScanMerger>(
      mergerOptions({"test_scan0", "test_scan1"}, "test_merged_scan"));
  auto helper = std::make_shared<rclcpp::Node>("laser_scan_merger_test");

  // laser0 coincides with base_link (z = 0 must not be filtered out by the
  // default min_height); laser1 is rotated by +90 degrees.
  tf2_ros::StaticTransformBroadcaster broadcaster(*helper);
  broadcaster.sendTransform({transform(helper->now(), "laser0", 0.0),
                             transform(helper->now(), "laser1", M_PI_2)});

  LaserScan::SharedPtr merged;
  auto sub = helper->create_subscription<LaserScan>(
      "test_merged_scan", 10,
      [&merged](LaserScan::SharedPtr msg) { merged = msg; });
  auto pub0 = helper->create_publisher<LaserScan>("test_scan0", 10);
  auto pub1 = helper->create_publisher<LaserScan>("test_scan1", 10);

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(merger);
  executor.add_node(helper);

  const auto deadline = std::chrono::steady_clock::now() + 20s;
  while (!merged && std::chrono::steady_clock::now() < deadline) {
    const auto stamp = helper->now();
    pub0->publish(singleRayScan(stamp, "laser0", 1.0F));
    pub1->publish(singleRayScan(stamp, "laser1", 2.0F));
    executor.spin_some();
    std::this_thread::sleep_for(50ms);
    executor.spin_some();
  }
  ASSERT_NE(merged, nullptr) << "no merged scan received";

  EXPECT_EQ(merged->header.frame_id, "base_link");
  std::vector<std::size_t> hits;
  for (std::size_t i = 0; i < merged->ranges.size(); ++i) {
    if (std::isfinite(merged->ranges[i])) {
      hits.push_back(i);
    }
  }
  ASSERT_EQ(hits.size(), 2U);

  const auto angle_of = [&merged](std::size_t index) {
    return merged->angle_min + index * merged->angle_increment;
  };
  // laser0 ray lands straight ahead, laser1 ray lands to the left
  EXPECT_NEAR(merged->ranges[hits[0]], 1.0, 1e-3);
  EXPECT_NEAR(angle_of(hits[0]), 0.0, 1.5 * merged->angle_increment);
  EXPECT_NEAR(merged->ranges[hits[1]], 2.0, 1e-3);
  EXPECT_NEAR(angle_of(hits[1]), M_PI_2, 1.5 * merged->angle_increment);
}

TEST_F(LaserScanMergerTest, RejectsTooFewTopicsWithoutStarting) {
  // An empty topic list with debug logging enabled used to crash.
  for (const auto& topics :
       std::vector<std::vector<std::string>>{{}, {"only_scan"}}) {
    std::shared_ptr<util::LaserScanMerger> merger;
    ASSERT_NO_THROW(merger = std::make_shared<util::LaserScanMerger>(
                        mergerOptions(topics, "unused_merged_scan")));
    EXPECT_EQ(merger->count_publishers("unused_merged_scan"), 0U);
  }
}

TEST_F(LaserScanMergerTest, RejectsTooManyTopicsWithoutStarting) {
  std::vector<std::string> topics;
  for (int i = 0; i < 10; ++i) {
    topics.push_back("many_scan" + std::to_string(i));
  }
  auto merger = std::make_shared<util::LaserScanMerger>(
      mergerOptions(topics, "many_merged_scan"));
  EXPECT_EQ(merger->count_publishers("many_merged_scan"), 0U);
}
