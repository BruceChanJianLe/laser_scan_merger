# A ROS2 Laser Scan Merger
![License](https://img.shields.io/badge/license-Apache%202.0-blue)
[![CI](https://github.com/BruceChanJianLe/laser_scan_merger/actions/workflows/ci.yml/badge.svg)](https://github.com/BruceChanJianLe/laser_scan_merger/actions/workflows/ci.yml)

> A multithreaded laser scan merger, aims to be blazingly fast.
> This package merges up to 9 laser scans with approximate time filter.

![Image](https://github.com/user-attachments/assets/f521140c-4b02-4bea-b2de-64526983cb3d)

## Parameters

| Parameter Name | Type | Default Value | Description |
| --- | --- | --- | --- |
| `scan_topics` | `std::vector<std::string>` | `[]` | List of input laser scan topics to merge. [2 <= scan_topics <= 9] |
| `scan_policies` | `std::vector<int64_t>` | `[]` | Sync policies for each scan topic [0 - reliable, 1 - best effort] |
| `merged_frame_id` | `std::string` | `"base_link"` | Frame ID for the merged laser scan output. |
| `output_topic` | `std::string` | `"merged_scan"` | Topic name to publish the merged laser scan. |
| `debug` | `bool` | `false` | Enables debug output/logging. |
| `moving_frames` | `bool` | `false` | Indicates if scan frames are moving, otherwise transformation will only be calculated once. |
| `queue_size` | `int` | `20` | How many sets of messages it should store from each input filter (by timestamp) while waiting for messages to arrive and complete their "set". Refer to `message_filters` package. |
| `angle_min` | `double` | `-π` | Minimum angle of the merged scan in radians. Defines the start of the angular range. [rad] |
| `angle_max` | `double` | `π` | Maximum angle of the merged scan in radians. Defines the end of the angular range. [rad] |
| `angle_increment` | `double` | `π / 180` | Angular resolution of the merged scan in radians. Smaller values provide higher resolution but larger message sizes. [rad] |
| `range_min` | `double` | `0.1` | Minimum valid range value in meters. Points closer than this distance will be ignored. [m] |
| `range_max` | `double` | `std::numeric_limits<double>::max()` | Maximum valid range value in meters. Points farther than this distance will be ignored. [m] |
| `inf_epsilon` | `double` | `1.0` | Epsilon value for handling infinite range readings. Used to determine when a range should be considered infinite. [m] |
| `use_inf` | `bool` | `true` | Enable reporting of infinite ranges as `+inf` instead of `range_max + inf_epsilon`. |
| `scan_time` | `double` | `1.0 / 30.0` | Expected time between scan rays in seconds. Used for time-based interpolation and synchronization. [s] |
| `min_height` | `double` | `std::numeric_limits<double>::lowest()` | Minimum height from `merged_frame_id` in which a point is considered. [m] |
| `max_height` | `double` | `std::numeric_limits<double>::max()` | Maximum height from `merged_frame_id` in which a point is considered. [m] |
| `tolerance` | `double` | `0.01` | Timeout for each TF lookup of a scan frame into `merged_frame_id`. [s] |

## Supported ROS 2 distributions

The `master` branch builds and is tested on ROS 2 Humble, Jazzy, Kilted and Lyrical.

## Install

### From binaries

Once the package is released into a distribution, install it with apt:

```bash
sudo apt install ros-$ROS_DISTRO-laser-scan-merger
```

### From source

1. Create a workspace and clone the package
```bash
mkdir -p ls_ws/src
cd ls_ws/src
git clone https://github.com/BruceChanJianLe/laser_scan_merger.git --recurse-submodules
```

`--recurse-submodules` also fetches the demo rosbag into `test/demo_scan_rosbag`. It is only needed for the demo.

2. Install dependencies and build
```bash
cd ls_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Usage

1. Run demo

The demo plays the rosbag from the [demo_scan_rosbag](https://github.com/BruceChanJianLe/demo_scan_rosbag) submodule and shows the merged scan in RViz, so it also needs `rviz2` and `ros2bag` (both included in `ros-$ROS_DISTRO-desktop`).

```bash
ros2 launch laser_scan_merger start_demo.launch.py bag:=src/laser_scan_merger/test/demo_scan_rosbag/demo_scan
```

2. Use your own robot config file
```bash
cd ls_ws/src/laser_scan_merger/config
mkdir your_robot_config
cp example/param.yaml your_robot_config/param.yaml
# Now you may update your param.yaml based on your own requirement
```

3. Launch your own robot config
```bash
ros2 launch laser_scan_merger start.launch.py robotname:=your_robot_config
```

With a binary install, point the launch file at a parameter file anywhere on disk instead:
```bash
ros2 launch laser_scan_merger start.launch.py params_file:=/path/to/param.yaml
```

## Code Formatting

This project uses [clang-format](https://clang.llvm.org/docs/ClangFormat.html) for code style.
CI checks formatting with clang-format 18. To format all C++ files:

```bash
git ls-files '*.cpp' '*.hpp' | xargs clang-format -i
```
