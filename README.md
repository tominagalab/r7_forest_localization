**Package Overview**

- **Description:** This package provides a simple ROS2 node that publishes point cloud files from a directory as `sensor_msgs/msg/PointCloud2` messages. It supports both `.ply` and `.pcd` file formats and publishes them sequentially at a configurable rate.

**Node**
- **Name:** `pointcloud_publisher_node`
- **Executable:** `pointcloud_publisher_node`
- **Purpose:** Load point cloud files (`.ply` / `.pcd`) from a directory and publish them on a topic for downstream processing or visualization.
- **Published topic:** `output_cloud` (`sensor_msgs/msg/PointCloud2`)

**Parameters**
- The node parameters are provided via a YAML file. See [config/pointcloud_params.yaml](config/pointcloud_params.yaml) for defaults.
- Important parameters:
  - **`ply_dir`:** Path to directory containing `.ply` and/or `.pcd` files. If empty, the node will log an error and not publish.
  - **`publish_rate`:** Publish rate in Hz (float, default `1.0`).
  - **`frame_id`:** `header.frame_id` to set on published messages (default `map`).

**Behavior / Notes**
- The node searches the configured directory and collects files with `.ply` or `.pcd` extensions (case-insensitive), sorts them by filename, and publishes them in order.
- Supported point type: `pcl::PointXYZRGB`. Files without color channels will still be read where possible; color values may be defaulted to zero.
- If a file fails to load, the node logs an error and continues to the next file.

**Building**
Run the following from your workspace root:
```bash
colcon build --packages-select r7_forest_localization
source install/setup.bash
```

**Running**
- Launch using the packaged launch file (will load parameters from `config/pointcloud_params.yaml` by default):
```bash
ros2 launch r7_forest_localization pointcloud_publisher.launch.py
```
- To specify a custom params YAML file:
```bash
ros2 launch r7_forest_localization pointcloud_publisher.launch.py params_file:=/full/path/to/params.yaml
```
- Alternatively run the node directly and pass parameters on the command line:
```bash
ros2 run r7_forest_localization pointcloud_publisher_node --ros-args -p ply_dir:=/path/to/dir -p publish_rate:=2.0 -p frame_id:=map
```

**Configuration File**
- Default config file: [config/pointcloud_params.yaml](config/pointcloud_params.yaml)
- Example contents:
```yaml
pointcloud_publisher_node:
  ros__parameters:
    ply_dir: '/path/to/pointclouds'
    publish_rate: 1.0
    frame_id: 'map'
```

**Troubleshooting**
- If no files are published, ensure `ply_dir` points to a directory containing `.ply` or `.pcd` files and that the node has read permissions.
- If launch cannot find the launch or config files after installation, ensure you built and sourced the workspace (`source install/setup.bash`) and that `launch`/`config` were installed (they are added to `CMakeLists.txt`).

**Extending**
- You can add parameters to `config/pointcloud_params.yaml` (e.g., output topic name, loop mode, file filtering patterns). If you add new parameters, expose them in the node implementation.

**License & Authors**
- Add your project's license and author information as appropriate.
