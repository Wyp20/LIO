# LIO · Hesai bridge benchmark

ROS Noetic · `auto_record_20260716_075831.bag` · 15–155 s · 1,396 lidar scans

## Timing and memory

Sorted by mean reported time. FF-LINS and BA-LINS measure two Ceres solves
per keyframe. The other rows measure individual scans.

| algo | RSS peak (MB) | avg ms | max ms | frames |
|------|---------------|--------|--------|--------|
| voxel_map_plus | 213.8 | 3.28 | 7.82 | 1384 |
| se3_lio | 288.3 | 6.51 | 9.14 | 1396 |
| super_lio | 185.6 | 7.03 | 10.56 | 1381 |
| pv_lio | 333.0 | 7.96 | 12.01 | 1383 |
| rvoxelmap | 374.6 | 11.10 | 27.66 | 1384 |
| point_lio | 213.8 | 12.99 | 29.23 | 1384 |
| fast_lio | 322.6 | 13.33 | 24.07 | 1383 |
| faster_lio | 179.7 | 18.16 | 31.21 | 1396 |
| bievr | 453.4 | 22.72 | 83.45 | 1394 |
| ff_lins | 1148.9 | 36.59 | 68.78 | 680 |
| ba_lins | 1156.8 | 42.38 | 82.21 | 681 |
| dlio | 502.7 | 55.79 | 152.46 | 1365 |
| akf_lio | 246.8 | 102.67 | 147.53 | 1384 |

The 140 s window took **60.17 s** for FF-LINS and **72.13 s** for BA-LINS,
including bag opening and node shutdown. Both ran without CPU pinning.
The other algorithms ran on CPU 0. All runs set OMP and TBB thread counts to 1.

## Bridge side views

![Side projections of the 13 point clouds in table order](docs/bridge_profiles.png)

Each view follows the cloud’s horizontal principal axis with equal horizontal
and vertical scales. Orange dashes mark horizontal. The projections preserve
pitch and curvature. FF-LINS and BA-LINS show a nearly level central span
and a slight drop at the right end. The physical deck grade is unknown.

## Reproduce

From a built ROS Noetic workspace, set `BAG` to the input file and run:

```bash
export LIO_WS="$PWD"
source /opt/ros/noetic/setup.bash
source devel/setup.bash
ALGOS="voxel_map_plus se3_lio super_lio pv_lio rvoxelmap point_lio fast_lio faster_lio bievr dlio akf_lio" CPUS=0 scripts/eval_hesai_1thread.sh "$BAG"
ALGOS="ff_lins ba_lins" CPUS=none scripts/eval_hesai_1thread.sh "$BAG"
```

`results/eval_1thread/` · [Hesai configs](configs/hesai/) · [ROS launches](launch/hesai/) · [Integration guide](docs/algo_adaptation_guide.md)
