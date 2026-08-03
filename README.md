# LIO Hesai Online Evaluation

ROS Noetic workspace for running multiple LIO algorithms online on Hesai bags
(lidar + IMU topics), with RViz enabled by default.

## Environment

```bash
export LIO_WS=/path/to/LIO   # this workspace root
source /opt/ros/noetic/setup.bash
source $LIO_WS/devel/setup.bash
```

Example bag:

```bash
BAG=/path/to/your.bag
```

## Single-thread offline evaluation

Algorithms are forced to **1 thread** (`MP_PROC_NUM=1`, `OMP/TBB_NUM_THREADS=1`,
`taskset -c 0`).

```bash
# Rebuild after thread / feeder changes
cd $LIO_WS && catkin_make -DCMAKE_BUILD_TYPE=Release -j$(nproc)

# Full offline eval (CPU%, mem%, frame ms, dense PCL ASCII clouds)
$LIO_WS/scripts/eval_hesai_1thread.sh "$BAG"

# Or one algo:
$LIO_WS/scripts/run_one.sh --algo fast_lio --bag "$BAG"
```

Results land in `results/eval_1thread/<bag>_<window>_1t/<algo>/`:
- `summary.json` — CPU/mem/frame timing
- `cloud_merged.txt` — dense published clouds (PCL ASCII, no downsample), under
  `/path/to/lio_eval_clouds/<tag>/<algo>/` by default (C++ `save_clouds_node`)
- `resources.csv`, `timing.json`, `run.log`
- Sorted CSVs: `summary_by_rss_peak.csv`, `summary_by_frame_max.csv`, `summary_by_frame_mean.csv`

### Eval summary (single-thread)

Sorted by mean frame time. Peak RSS = process peak memory.
Window: `auto_record_20260716_075831` 15–155s, `OMP/TBB_NUM_THREADS=1`.
`ff_lins` used `--cpus none` (no `taskset`); others used `taskset -c 0`.
FF-LINS `[Frame Time]` is per keyframe/FGO (~680), not every lidar scan.

| algo | RSS peak (MB) | avg ms | max ms | frames |
|------|---------------|--------|--------|--------|
| voxel_map_plus | 209.0 | 3.09 | 4.25 | 1384 |
| se3_lio | 288.9 | 6.69 | 16.71 | 1394 |
| super_lio | 182.9 | 7.15 | 9.75 | 1381 |
| pv_lio | 331.0 | 8.02 | 9.99 | 1383 |
| rvoxelmap | 376.9 | 10.87 | 17.67 | 1384 |
| point_lio | 205.7 | 12.91 | 19.65 | 1384 |
| fast_lio | 321.8 | 13.15 | 26.66 | 1383 |
| faster_lio | 175.8 | 20.17 | 43.59 | 1396 |
| ff_lins | 1148.9 | 20.64 | 40.32 | 680 |
| bievr | 452.2 | 23.33 | 83.32 | 1394 |
| dlio | 485.1 | 53.13 | 141.87 | 1365 |
| akf_lio | 263.0 | 107.05 | 148.35 | 1384 |

## Online run (algorithm + RViz)

Start **one** algorithm in a terminal (do not pass `bag_path`; leave it empty for topic mode).
In another terminal, play the bag.

```bash
rosbag play --clock "$BAG" /lidar_topic /imu_topic
```

Optional:

```bash
rosparam set /use_sim_time true
```

Disable visualization with `rviz:=false` if needed.

### Algorithms

```bash
roslaunch $LIO_WS/launch/hesai/faster_lio_online.launch
roslaunch $LIO_WS/launch/hesai/fast_lio.launch
roslaunch $LIO_WS/launch/hesai/point_lio.launch
roslaunch $LIO_WS/launch/hesai/pv_lio.launch
roslaunch $LIO_WS/launch/hesai/akf_lio.launch
roslaunch $LIO_WS/launch/hesai/voxel_map_plus.launch
roslaunch $LIO_WS/launch/hesai/rvoxelmap.launch
roslaunch $LIO_WS/launch/hesai/super_lio.launch
roslaunch $LIO_WS/launch/hesai/dlio.launch
roslaunch $LIO_WS/launch/hesai/ff_lins.launch          # online topics
# offline: roslaunch .../ff_lins.launch bag_path:=$BAG is_read_bag:=true rviz:=false
roslaunch $LIO_WS/launch/hesai/se3_lio.launch
```

### Newly added: FF-LINS / SE3-LIO

| Algo | Status | Notes |
|------|--------|-------|
| `ff_lins` | ROS1, in `src/FF-LINS` | Native bag reader + Hesai `lidar_type: 4`. Config: `configs/hesai/ff_lins.yaml`. IMU expected **Front-Right-Down**. Dense cloud: `/cloud_registered`. |
| `se3_lio` | ROS1, in `src/se3-lio` (catkin pkg `ros/`) | Build: `catkin build se3_lio --cmake-args -DLIDAR_TYPE=hesai`. Config: `configs/hesai/se3_lio.yaml`. Cloud: `/local/cloud_registered`. |

- 新算法接入清单：[`docs/algo_adaptation_guide.md`](docs/algo_adaptation_guide.md)
- Star 列表调研：[`docs/gdut_kyle_lio_stars.md`](docs/gdut_kyle_lio_stars.md)

### BIEVR (needs Ceres shared library path)

BIEVR links against a locally built `libceres.so.4`. Export the library path
**before** launching, otherwise you get
`error while loading shared libraries: libceres.so.4`.

```bash
export LD_LIBRARY_PATH="${HOME}/.local/lib:${HOME}/.cache/ceres-build/build/lib:${LD_LIBRARY_PATH}"

# Online (subscribe topics + rosbag play)
roslaunch $LIO_WS/launch/hesai/bievr_online.launch

# Or offline (node reads the bag itself)
# roslaunch $LIO_WS/launch/hesai/bievr.launch rosbag:=$BAG
```

## Notes

- Leave `bag_path` empty for online mode. A non-empty `bag_path` makes the node
  read the rosbag internally (offline) and exit when the bag ends.
- Configs live under `configs/hesai/`; launches under `launch/hesai/`.
- Headless smoke/benchmark scripts force `rviz:=false` via `scripts/run_one.sh`.
