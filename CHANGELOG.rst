^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package laser_scan_merger
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* docs: install instructions, supported distros and corrected defaults
  Document apt and source installs, the demo bag argument, the params_file launch argument, the lowest() min_height default and the tolerance unit.
* ci: build and test on humble, jazzy, kilted and lyrical
  Each distro builds in the official ros:<distro>-ros-base image from a checkout without submodules (as bloom releases it), checks that test/ is not installed and runs colcon test. A separate job checks formatting with clang-format 18.
* build: install only user-facing files, enable linters, add tests
  - install config, launch and rviz via ament_auto_package; stop installing
  test/ (demo rosbag submodule) and the duplicate include/include tree
  - enable ament_lint_common including copyright and cpplint; uncrustify
  stays off because the project is formatted with clang-format (Google
  style), which uncrustify's ROS style contradicts
  - add CONTRIBUTING.md required by ament_copyright
  - add a gtest that merges two scans from differently rotated frames and
  checks invalid scan_topics configurations do not start the merger
  - drop the unused pcl_ros dependency, declare geometry_msgs, launch,
  launch_ros and ament_cmake_gtest
* fix(launch): do not read the demo rosbag from the install space
  - start_demo.launch.py takes the rosbag path as a required bag argument;
  the rosbag submodule is no longer installed
  - start.launch.py defaults robotname to example and accepts params_file
  so binary installs can use a parameter file outside the package
  - add license headers and make both files flake8 clean
* fix: build on humble to lyrical and fix merger correctness bugs
  Portability (master did not compile on kilted or lyrical):
  - include the .hpp message_filters, tf2 and tf2_ros headers (lyrical
  removed the .h ones, kilted deprecates them)
  - register one generic synchronizer callback that drops the NullType
  padding humble and jazzy pass, instead of 9-argument std::function
  types that kilted's variadic message_filters rejects
  - create subscribers with rclcpp::QoS when available (kilted and newer;
  lyrical removed the rmw_qos_profile_t overload)
  - collapse the 8 initLaserSync specializations into one index_sequence
  template and type-erase the synchronizer
  Correctness:
  - tolerance was passed to Duration::from_nanoseconds, so the TF timeout
  was 0.01 ns instead of 0.01 s
  - min_height defaulted to numeric_limits<double>::min() (smallest
  positive double), dropping every point on the merged frame's z = 0
  plane; default to lowest()
  - merged_frame_id defaulted to "" although documented as base_link
  - the std::execution::par_unseq loop raced on shared ranges and logged
  from an unsequenced context; iterate sequentially
  - a point at exactly angle_max indexed one past the end of ranges
  - debug logging with an empty scan_topics list erased before begin()
  - reject non-positive angle_increment or angle_max <= angle_min
  - do not start subscriptions or the TF listener thread when the
  parameters are invalid
  - use pcl::PointXYZ: intensity is unused and scans without intensities
  spammed "Failed to find exact match for field 'intensity'"
  - header guard instead of #pragma once, include order for cpplint
* wip: more structure code
* chore: configs for formatting code
* docs: words on formatting
* chore: proper url to package
* chore: ignore some files
* chore: remove duplicated header
* fix: submodule should be http for others to use
* chore: clean up start demo launch file
* chore: remove unused params
* docs: update readme with params and proper example
* wip: lowered to c++20 for compatibility with humble
* docs: add build and usage instructions
* chore: sync submod
* wip: update path to rosbag
* submod: add rosbag submodule
* chore: update demo.rviz configuration
* docs: add demo gif
* wip: add config, rviz and launch dirs
* wip: add source for merging 9 laser scans
* wip: add test dir
  Still deciding whether to include demo_scan rosbag. Perhaps it can be a
  submodule.
* wip: add cmake and package.xml
* docs: Update README.md
* Initial commit
* Contributors: CHAN JIAN LE, Chan Jian Le
