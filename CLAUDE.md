# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## What this is

Partial code release of the ICRA 2024 paper *"A Point-to-distribution Degeneracy Detection Factor for LiDAR SLAM using Local Geometric Models"* (Ji et al.). It is a ROS 1 (Noetic) catkin package `degeneracy_detection` built on a fork of koide3's `ndt_omp`. A single node (`align`) registers each incoming LiDAR scan against the previous one with OpenMP NDT and, at the first Newton iteration, takes the eigenvalues of the 6x6 NDT score Hessian. The largest eigenvalue (closest to zero; the Hessian is negative definite near a maximum) is the **degeneracy factor**: it is printed to stdout and, if negative, appended to the file at the `save_path` ROS parameter. In a degenerate scene (e.g. a long corridor) its magnitude collapses. The README notes that the paper's voxel-segmentation step is not released.

## Build

```
mkdir -p catkin_ws/src && cd catkin_ws/src && git clone https://github.com/jisehua/Degenerate-Detection.git degeneracy_detection
cd .. && catkin_make -DCMAKE_BUILD_TYPE=Release
```
Needs `pcl_ros`, `roscpp`, `visualization_msgs`, PCL >= 1.7 and OpenMP. The `ROS_VERSION==2` branch of `CMakeLists.txt` only builds the library (no node; the node uses `ros/ros.h`).

## Run

```
roslaunch degeneracy_detection start.launch   # upstream: align node + RViz, hard-coded save_path under /home/ji
rosbag play <bag with /velodyne_points>
```
Parameters: `/resolution_value` (NDT voxel size, default 1.0, launch uses 2.0), `/save_path` (output text file, one factor per line). `pub_mark` in `voxel_grid_covariance_omp_impl.hpp` toggles RViz voxel markers. `scripts/chart.py` is an (incomplete) live plot of the save file. `msg/D_ours.txt` is a sample of the authors' output.

## Architecture

- `src/align.cpp`: `Registration` class; subscribes `/velodyne_points`, 0.2 m voxel downsampling, `pclomp::NormalDistributionsTransform` (DIRECT7 neighbour search) between consecutive scans.
- `include/pclomp/ndt_omp_impl.hpp`: `computeTransformation()` contains the degeneracy factor (eigen-decomposition of the Hessian on the first iteration, written to `save_path`). It reads `save_path` through a `ros::NodeHandle`, so the library requires an initialised ROS node.
- `include/pclomp/voxel_grid_covariance_omp_impl.hpp`: voxel Gaussian fitting; publishes voxel markers on `/visualization_marker` (and sleeps 10 x 10 ms per call); `getNeighborhoodAtPoint` also computes an (unused) mean Mahalanobis distance `D2` of the point to neighbouring distributions — the point-to-distribution term. Note it dereferences `leaf_iter` before checking it against `leaves_.end()` (undefined behaviour, did not crash in testing).
- `gicp_omp*`: unchanged GICP from ndt_omp, unused by the node.

## Docker (replication)

Files added for the replication (untracked): `Dockerfile`, `docker/demo.launch`, `docker/synthetic_lidar.py`, `docker/run_demo.sh`, `docker/run_bag.sh`.

```
docker build --progress=plain -t osrr/jisehua__degenerate-detection:demo .
docker run --rm --name osrr_degdet -e NVIDIA_VISIBLE_DEVICES=void osrr/jisehua__degenerate-detection:demo
```
The default command (`docker/run_demo.sh`) launches `align` with a synthetic VLP-16 (`synthetic_lidar.py`): 8 scans in a feature-rich hall, then 8 in an endless corridor (0.1 m/scan). It reads the factors from `save_path` and prints `[demo] RESULT: PASS` if mean |D| in the corridor is < 0.3 x that in the hall (observed ≈ 0.046). Real data: `docker/run_bag.sh <bag> [topic] [rate] [duration] [resolution]` (mount the bag with `-v`), e.g. hdl_graph_slam's `hdl_400.bag`. CPU only; no GPU needed.
