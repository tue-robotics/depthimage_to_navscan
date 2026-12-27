# depthimage_to_navscan

[![CI](https://github.com/tue-robotics/depthimage_to_navscan/actions/workflows/main.yml/badge.svg)](https://github.com/tue-robotics/depthimage_to_navscan/actions/workflows/main.yml)

Packages for processing a depth camera image for use in robot navigation

- `depthimage_to_navscan`: library that turns a depth image into obstacle points (`DepthSensorIntegrator`)
- `depthimage_to_navscan_rgbd`: node that applies it to an [rgbd](https://github.com/tue-robotics/rgbd) stream and
  publishes the obstacle points as a `sensor_msgs/msg/PointCloud2`

The `master` branch is ROS 2 (Jazzy and Rolling). The ROS 1 version is on the
[`ros1`](https://github.com/tue-robotics/depthimage_to_navscan/tree/ros1) branch. See [MIGRATION.md](MIGRATION.md) for
what changed for users of the library and the node.

## depthimage_to_navscan_rgbd

Executable `depthimage_to_navscan_rgbd`, or component `depthimage_to_navscan_rgbd::DepthimageToNavscanRGBD`.

It publishes the obstacle points on `~/navscan` (`sensor_msgs/msg/PointCloud2`), in `frame_id`.

| Parameter            | Type   | Default    | Description                                                                 |
|----------------------|--------|------------|-----------------------------------------------------------------------------|
| `rgbd_topic`         | string | (required) | RGBD topic to subscribe to                                                  |
| `frame_id`           | string | (required) | Frame in which the navscan points are computed and published                |
| `rate`               | double | `100.0`    | Processing rate [Hz], greater than 0                                        |
| `slope_threshold`    | double | (required) | Floor slope above which a point is an obstacle                              |
| `floor_slope_height` | double | (required) | Height [m] above which a point is always an obstacle; below it, the slope is checked |
| `min_distance`       | double | (required) | Minimal distance [m] of an obstacle                                         |
| `max_distance`       | double | (required) | Maximal distance [m] of an obstacle                                         |
| `max_height`         | double | (required) | Obstacles above this height [m] are ignored                                 |
| `num_samples`        | int    | (required) | Number of image columns to sample; 0 or more than the width: all            |
| `slope_window_size`  | int    | (required) | Number of image rows over which the floor slope is computed                 |

All parameters are read-only: they are read once, at startup.

Example:

```bash
ros2 launch depthimage_to_navscan_rgbd example.launch.py
```
