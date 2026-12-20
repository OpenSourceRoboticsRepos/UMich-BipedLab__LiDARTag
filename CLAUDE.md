# CLAUDE.md

## What this is

LiDARTag (Huang, Wang, Ghaffari, Grizzle, RA-L 2021): a fiducial marker system
for LiDAR point clouds. A ROS 1 (Melodic) C++ node (`lidartag_main`) takes a
full LiDAR scan, finds depth-discontinuity features, clusters them, validates
clusters (point counts, plane fit, boundary points), estimates the tag pose by
minimising an L1-inspired fitting error (NLopt, MMA), and decodes the tag16h6
ID by an RKHS inner product against a function dictionary (`lib/<size>/`).

## Build

Catkin package `lidartag`; needs `LiDARTag_msgs`, PCL, TBB, NLopt (with CMake
config), `velodyne_pointcloud`, Qt5 and Boost 1.65 (uses `signals`). Eigen 3.4 is
bundled in `internal_eigen3/`. CMakeLists uses `-O3 -march=native -std=c++17`.

## Run

`roslaunch lidartag LiDARTag_twotags.launch` (parameters in
`launch/LiDARTag_master.launch`) and play a bag on `/velodyne_points`
(32-beam, with ring field). `launch/cartographer.launch` and `H3D.launch` are
the false-positive configurations of the paper. RViz config in `rviz/`.

Outputs: `/LiDARTag/lidar_tag/LiDARTagDetectionArray` (cluster points, no
pose/ID unless `calibration`), and, with `log_data`, text logs in
`outputs_path`: `stats.txt` (per-step cluster rejections), `timing_all.txt`,
`tag_size<s>pose.txt` (iter, id, rotation index, translation, rotation matrix).
The `LiDARTagPose` topic stays empty (its `_tagToRobot()` call is commented out).

## Architecture

- `src/lidartag.cc`: node, parameter loading, main loop, feature detection,
  cluster validation, logging.
- `src/lidartag_cluster.cc`: feature linkage/clustering.
- `src/lidartag_pose.cc`: pose cost and NLopt optimisation.
- `src/lidartag_decode.cc`: RKHS decoding, function dictionary loading.
- `src/lidartag_rviz.cc`: markers and detection-array publishing.
- `matlab/`: table generation and dictionary building (MATLAB).

## Docker (replication)

- `Dockerfile`: `ros:melodic-perception-bionic`, ROS apt source repaired,
  NLopt 2.7.0 from source, catkin build with 3 jobs, non-root user `demo`.
- `docker/run_demo.sh` (default CMD): synthetic positive control
  (`docker/synth_tag_eval.py`, simulated VLP-32C scans of a 1.22 m diamond tag
  at Table I distances) + false-positive test on a Google Cartographer
  Deutsches Museum bag mounted at `/data` (`docker/eval_logs.py`); prints
  `[demo] RESULT: PASS|FAIL`.
- `docker/launch/*.launch`: headless launches that include the authors'
  launch files and override output path, logging and threads.
- `docker/fetch_cartographer.sh`: downloads the 253 MB public bag.

```
docker build -t osrr/umich-bipedlab__lidartag:demo .
docker/fetch_cartographer.sh <data>
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro osrr/umich-bipedlab__lidartag:demo
```
