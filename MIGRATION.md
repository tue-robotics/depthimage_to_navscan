# Migrating from ROS 1 to ROS 2

The ROS 1 version is on the [`ros1`](https://github.com/tue-robotics/depthimage_to_navscan/tree/ros1) branch. This
page lists what changed for users of the library and of the node.

## depthimage_to_navscan (library)

The class keeps its name and its methods. No public API was renamed.

| ROS 1 | ROS 2 |
|---|---|
| `#include <depthimage_to_navscan/depthimage_to_navscan.h>` | `#include <depthimage_to_navscan/depthimage_to_navscan.hpp>` |
| `imageToNavscan(std::vector<geo::Vector3>&, const cv::Mat&, const geo::Pose3D sensor_pose)` | `imageToNavscan(std::vector<geo::Vector3>&, const cv::Mat&, const geo::Pose3D& sensor_pose)` (source compatible) |
| `find_package(catkin REQUIRED COMPONENTS depthimage_to_navscan)` | `find_package(depthimage_to_navscan REQUIRED)` |
| `target_link_libraries(<tgt> ${catkin_LIBRARIES})` | `target_link_libraries(<tgt> depthimage_to_navscan::depthimage_to_navscan)` |

The getters and `isInitialized()` are `[[nodiscard]]`, so ignoring their result is a compiler warning now.

## depthimage_to_navscan_rgbd (node)

The executable keeps its name, `depthimage_to_navscan_rgbd`, and the node name stays `depthimage_to_navscan_rgbd`. It
is now also a component: `depthimage_to_navscan_rgbd::DepthimageToNavscanRGBD`. The output topic stays `~/navscan`.

### Parameters

The parameter names didn't change. They are declared ROS 2 parameters now, and read-only.

| Parameter | ROS 1 | ROS 2 |
|---|---|---|
| `rgbd_topic`, `frame_id` | required | required: the node throws at startup when one is missing |
| `rate` | optional, `100` | optional, `100.0`; the node throws at startup when it isn't greater than 0 |
| `slope_threshold`, `floor_slope_height`, `min_distance`, `max_distance`, `max_height`, `num_samples`, `slope_window_size` | required | required: the node throws at startup when one is missing |

**Behaviour change: `floor_slope_height` is used now.** The ROS 1 node read `floor_slope_height` from the
`slope_threshold` parameter, so it ran with `floor_slope_height == slope_threshold`. A config with
`slope_threshold: 1.0` and `floor_slope_height: 0.2` ran with a height threshold of 1.0 m and now runs with 0.2 m.
To keep the old behaviour, set `floor_slope_height` to the value of `slope_threshold`.

A parameter file needs the ROS 2 layout:

```yaml
# ROS 1
frame_id: base_link
rgbd_topic: rgbd

# ROS 2
/**:
  ros__parameters:
    frame_id: base_link
    rgbd_topic: rgbd
```

Write the floating-point parameters with a decimal point: `rate: 10.0`, `min_distance: 0.0`. ROS 1 read `rate: 10`
as a double; ROS 2 refuses an integer for a double parameter and the node aborts at startup with
`InvalidParameterTypeException`.

The example config used `map_frame`, which the node never read. It uses `frame_id` now.

### Processing

- The node polls `rgbd::ImageBuffer::nextImage()` from a timer at `rate`, and the image buffer matches images with TF
  at `rate` too. The ROS 1 loop blocked in `waitForRecentImage()` for one cycle.
- An image whose camera model can't initialise the integrator is logged and skipped. The ROS 1 node exited.

### Launch

`example/example.launch` is `example/example.launch.py`:

```bash
ros2 launch depthimage_to_navscan_rgbd example.launch.py
```
