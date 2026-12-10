# LIBRA Tools

Supplemental ROS2 tools for the LIBRA Project to track, record, and analyze specific data. Prepare your environment by running the following commands in the `ros2_ws` directory.

```bash
colcon build --packages-select libra_tools
. install/setup.bash
```

- [Tip Path Utilities](#tip-path-utilities)
    - [*`libra_tools/path_publisher.py`*](#libra_toolspath_publisherpy)
    - [*`libra_tools/path_to_csv.py`*](#libra_toolspath_to_csvpy)
    - [*`scripts/camera_path_analyzer.py`*](#scriptscamera_path_analyzerpy)
    - [*`scripts/path_visualizer.py`*](#scriptspath_visualizerpy)
    - [*`scripts/generate_libra1_top_view.py`*](#scriptsgenerate_libra1_top_viewpy)
- [Easy Experiment Recording](#easy-experiment-recording)
    - [*`scripts/record_run.bash`*](#scriptsrecord_runbash)

## Tip Path Utilities

### *`libra_tools/path_publisher.py`*

ROS2 node that publishes **persistent** path messages (`nav_msgs/Path`) by tracking the TF between the RealSense camera link and the base.

Usage:

```bash
ros2 run libra_tools path_publisher
# You can also set params during runtime
ros2 param set /tip_path_publisher base_frame_id "map"
ros2 param set /tip_path_publisher child_frame_id "camera_link"
```

### *`libra_tools/path_to_csv.py`*

ROS2 node that reads the entire history of path messages (`nav_msgs/Path`) of the default ROS2 domain and saves the timestampted poses to `tip_path.csv`.

> ***NOTE:*** Since this node reads all persistent path messages at once, it should be run **at the end** of an experiment or rosbag.

Usage:

```bash
ros2 run libra_tools path_to_csv
```

### *`scripts/camera_path_analyzer.py`*

Helper script that reads a `.csv` file with timestamped poses and models a RealSense D456's resulting FOV using Monte-Carlo ray-casting.

Usage:

```bash
python3 camera_path_analyzer.py
```

### *`scripts/path_visualizer.py`*

Helper script that plots a tip path `.csv` file in 2D (top view) and 3D. Passing the `--pose` flag renders LIBRA-I under the 2D path (uses the URDF, so ROS2 must be sourced).

Usage:

```bash
python3 path_visualizer.py tip_path.csv
python3 path_visualizer.py tip_path.csv --pose 0 0 -30 80 0 0
```

### *`scripts/generate_libra1_top_view.py`*

Helper script that draws the whole LIBRA-I URDF in 2D (top view) as a transparent image (ROS2 must be sourced). Can render a single pose as a PNG or an entire run as a GIF. Passing the `--crop-at-base` flag cuts the image at the base (Y = 0), matching `path_visualizer.py`'s 2D plot. It prints the image edges (m) for placing the image.

Usage:

```bash
# One pose (deg): ROLL PITCH J1 J2 J3 MANIP
python3 generate_libra1_top_view.py --pose 0 0 -30 80 0 0
# One pose from a LIBRA-I trajectory CSV
python3 generate_libra1_top_view.py --csv sdc_24_poses.csv --row 2 --crop-at-base
# GIF of a rosbag
python3 generate_libra1_top_view.py --bag <rosbag_dir> --angles <actual|target> --speed 10
```

## Easy Experiment Recording

### *`scripts/record_run.bash`*

Records relevant ROS2 topics to `<experiment_dir>/log/rosbag2_<date>_<time>_<profile>/`. There are currently two groups:

- `full`: everything needed to replay SLAM and rebuild an online map (camera, LIDAR, odometry, `/mapGraph`).
- `light`: joint data, counterweight, IMU (camera @ tip), and logs only.

Usage:

```bash
./record_run.bash <experiment_dir> <full|light>
# Press Ctrl+C to stop
```

> ***NOTE:*** For `full` runs, launch `libra_slam.launch.py` with `working_dir:=<experiment_dir>` so the run's RTAB-Map database is saved next to its rosbag.
