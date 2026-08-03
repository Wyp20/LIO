# 算法适配指南（Hesai / ROS Noetic）

后续往本仓库加新 LIO 时，按本文清单改。已接入算法的差异表见文末；FF-LINS / SE3-LIO 的专项坑见 [`gdut_kyle_lio_stars.md`](gdut_kyle_lio_stars.md) §4.1–4.2。

---

## 1. 目标与约定

把上游算法接到统一评测框架。接入时除话题/外参/离线 bag/`[Frame Time]` 外，务必做完：

1. **重力对齐**（§2.5）— 静止 IMU → `R_align`，世界系 `g≈(0,0,-g)`  
2. **稠密云发布**（§2.6）— 世界系 undistort/`raw` 全分辨率云，并登记 cloud saver 话题  

| 项 | 约定 |
|----|------|
| 工作空间 | `LIO_WS`（本仓根目录） |
| 传感器话题 | `/lidar_points` + `/fvs/imu_raw`（见 `configs/hesai/common.yaml`） |
| 外参 | `common.yaml` 的 `extrinsic_T` / `extrinsic_R`（ROS **FLU**） |
| 在线 | `bag_path` 为空 → 订阅话题 + 外部 `rosbag play` |
| 离线评测 | 非空 `bag_path` → 节点内读 bag，读完退出 |
| 时间窗 | `LIO_BAG_START_SEC` / `LIO_BAG_DURATION_SEC` 或 rosparam `/bag_start_sec`、`/bag_duration_sec`（相对 bag 首条消息） |
| 单线程 | 编译 `MP_PROC_NUM=1`；运行 `OMP/TBB/MKL_NUM_THREADS=1`；默认 `taskset -c 0`（个别算法用 `--cpus none`） |
| 计时日志 | 每处理一帧（或关键帧）打印：`[Frame Time] <ms> ms` |
| 稠密点云 | 发布世界系点云；由 `lio_cloud_saver` 订阅并写出 `cloud_merged.txt` |
| 结果目录 | `results/eval_1thread/<tag>/<algo>/`；云默认在 `CLOUD_ROOT/<tag>/<algo>/` |

---

## 2. 接入检查清单（按顺序）

### 2.1 拉源码

在 `scripts/00_clone.sh` 增加克隆规则：

- 目标目录：`$LIO_WS/src/<Repo>`（或文档写明的 catkin 包路径）
- 去掉嵌套 `.git`（`strip_nested_git`），避免子模块干扰
- 特殊情况：
  - 工作区加密 / 嵌套 git 异常 → `git archive` 或 zip 解压（如 FF-LINS、se3-lio）
  - 上游含 ros1+ros2 → 对不用的目录 `CATKIN_IGNORE`（如 `se3-lio/ros/ros1`、`BIEVR ros2`）
  - 上游是 monorepo → 扁平化到本仓可编包（如 Super-LIO）

### 2.2 去 Livox / 强制单线程编译

在 `scripts/01_strip_livox_and_mp.sh`（或等价手工改）中：

- `package.xml` / `CMakeLists.txt` 去掉 `livox_ros_driver` 依赖
- 增加 `DISABLE_LIVOX`（或 `#ifdef` 关掉 CustomMsg 路径）
- 设置 `MP_PROC_NUM=1`（若上游用多进程点云）
- vendored `thirdparty/livox_ros_driver` 需注释掉编译目标（faster-lio、AKF-LIO）

### 2.3 离线 bag 回放

**优先**接入共享头文件：

```text
include/offline_bag_feed.hpp   →  namespace lio_offline::BagFeeder
```

用法要点：

1. 从 `/bag_path` 或私有 `~bag_path` / 环境读取路径；空则走在线订阅
2. `BagFeeder::open(bag, lid_topic, imu_topic)` 后按时间戳调现有 IMU/LiDAR 回调
3. 自动尊重 `LIO_BAG_*` / `/bag_*_sec` 时间窗
4. CMake：把 `$LIO_WS/include` 加进 `include_directories`

若上游已有 bag 读取（faster_lio offline binary、BIEVR `rosbag:=`、FF-LINS `is_read_bag`）：

- 仍须支持同一套时间窗环境变量
- 读完后节点应退出（或 `required="true"` 让 launch 退出），避免 `static_tf` / 旁路节点拖住评测

### 2.4 `[Frame Time]`

在主处理循环（去畸变 + 匹配/优化结束后）打印：

```cpp
std::cout << "[Frame Time] " << frame_ms << " ms" << std::endl;
```

- `scripts/parse_timing.py` 用正则 `\[Frame Time\]\s+([0-9.]+)\s*ms` 解析
- 粒度写进 README：多数是「每雷达帧」；FF-LINS 是「每关键帧 FGO」
- 计时只含算法本体，不含 rosbag play / RViz（但在线开 RViz 会间接拖慢墙钟）

### 2.5 重力对齐（IMU 初始化）

车载 / 手持启动时 IMU 往往不水平，世界系需要「把平均加速度对齐到重力方向」。本仓要求：**静止初始化后，世界重力为 `(0, 0, ±g)`（或上游约定的固定向量），姿态去掉多余 yaw，地图 z 轴朝上可比较。**

#### 标准做法（FAST-LIO / PV-LIO / SE3-LIO）

1. 攒一段静止 IMU，算 `mean_acc`
2. `R_align = FromTwoVectors(mean_acc.normalized(), (0,0,1))`（或等价 `SO3`）
3. 去掉 `R_align` 的 yaw，避免航向被重力初始化锁死
4. 初值：`R0 = R_align`，`g_w = (0,0,-9.81)`，`ba≈0`，`bg≈mean_gyr`

参考实现：`src/se3-lio/cpp/se3_lio/core/state_predict.cpp` 中 `getInitGrav()` + `initState()`（上游曾写好 `getInitGrav` 却未调用，接入时必须接上）：

```cpp
const Eigen::Matrix3d R_align = getInitGrav();  // mean_acc → +Z，再去 yaw
init_state_.pose.block<3, 3>(0, 0) = R_align;
init_state_.grav = Eigen::Vector3d(0.0, 0.0, -9.81);
```

#### 检查清单

| 检查项 | 说明 |
|--------|------|
| 上游是否已有对齐函数未调用 | 如 SE3：补调用，不要只留死代码 |
| 重力向量符号 / 坐标系 | FLU 下常用 `g=(0,0,-g)`；若 IMU 已转 FRD（FF-LINS），姿态初始化公式要跟坐标系一致 |
| 配置项 | 有的包暴露 `mapping/gravity`、`kf_align_gravity`、`gravity_norm`——Hesai 配置里打开或与 `9.81` 对齐 |
| 验收 | 短窗跑完后点云地面应接近水平；若整体倾斜 几十度，多半是未对齐或外参/IMU 轴反了 |

### 2.6 稠密点云发布

评测存云（`save_clouds_node`）订阅的是**世界系、尽量稠密的去畸变云**，不是匹配用的降采样特征云。

#### 发布什么

| 应发布 | 不要只发 |
|--------|----------|
| 去畸变后的 **raw / undistort 全分辨率**（或 `point_filter_num` 后的全扫描）变换到 world | 体素/特征降采样后的 match cloud |
| 话题稳定、每帧（或每关键帧）都有 | 仅 body 系、或仅 map 局部块且无位姿 |

FAST-LIO 模式（`dense_publish_en`）：

```cpp
// dense_pub_en ? feats_undistort : feats_down_body
PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
// → /cloud_registered（world）
```

SE3-LIO 接入补丁（同类问题：上游默认发匹配云）：

```cpp
// Publish dense undistorted cloud (raw_lidar), not the voxel-downsampled match cloud
const auto &cloud_pub =
    synced_measurement->raw_lidar.points.empty() ? synced_measurement->lidar
                                                 : synced_measurement->raw_lidar;
pubCloudWorld(pub_cloud_world_, cloud_pub, state, "map");  // /local/cloud_registered
```

FF-LINS：打开 `is_use_visualization: true`；稠密去畸变世界系云发 **`/cloud_registered`**（全分辨率 `map_full`），`/lidar/current` 仍为降采样 RViz 云。

#### 配置 / 注册

1. yaml 打开发布开关，例如：
   ```yaml
   publish:
     scan_publish_en: true
     dense_publish_en: true    # FAST-LIO 系
   # 或 bievr: publish_all_clouds: true
   # 或 ff_lins: is_use_visualization: true
   ```
2. 确认话题名，写入 **两处**：
   - `src/lio_cloud_saver/src/save_clouds_node.cpp` → `kDefaultTopics`
   - `scripts/save_clouds.py` → `DEFAULT_TOPICS`
3. 冒烟：`rostopic hz <topic>` 有数据；`cloud_merged.txt` 体积应与同窗其它 dense 算法同量级（FF-LINS 关键帧除外）

### 2.7 Hesai 配置

新增 `configs/hesai/<algo>.yaml`：

1. 话题对齐 `common.yaml`：`/lidar_points`、`/fvs/imu_raw`
2. 外参对齐 `extrinsic_T` / `extrinsic_R`（注意算法约定是 `T_imu_lidar` 还是 `T_lidar_imu`、四元数顺序 wxyz/xyzw）
3. **`lidar_type` 枚举因包而异**，不要照抄别的包的数字；在该包源码里查 Hesai/Pandar 枚举
4. **重力 / 初始化**：打开或对齐 `gravity`、`kf_align_gravity` 等（见 §2.5）
5. **稠密发布**：`dense_publish_en` / 等价开关为 true（见 §2.6）
6. 参数尽量与相近已接入算法对齐（本仓常用对照：`pv_lio.yaml` 的体素层）

### 2.8 Launch

新增 `launch/hesai/<algo>.launch`：

```xml
<arg name="bag_path" default=""/>
<arg name="rviz" default="true"/>
<arg name="config" default="$(env LIO_WS)/configs/hesai/<algo>.yaml"/>
<!-- 同时写全局与私有，兼容不同节点读法 -->
<param name="bag_path" value="$(arg bag_path)"/>
<param name="/<node_name>/bag_path" value="$(arg bag_path)"/>
```

- 评测由 `run_one.sh` 传 `rviz:=false`
- 若还有长期挂着的 `static_transform_publisher`，主节点加 `required="true"`，保证离线结束后 launch 退出

### 2.9 注册到评测脚本

| 文件 | 改动 |
|------|------|
| `scripts/run_one.sh` | `ALGOS` 帮助列表；`case` 分支（多数走通用 `bag_path` launch；特殊见下） |
| `scripts/eval_hesai_1thread.sh` | 默认 `ALGOS` 追加 |
| `scripts/smoke_all.sh` / `benchmark_all.sh` | 同上 |
| `scripts/save_clouds.py` | `DEFAULT_TOPICS[<algo>] = "..."` |
| `src/lio_cloud_saver/src/save_clouds_node.cpp` | `kDefaultTopics` 同样加一条 |

`run_one` 分支模式：

| 模式 | 适用 | 要点 |
|------|------|------|
| 通用 `bag_path` | fast_lio、point_lio、pv_lio、akf_lio、voxel_map_plus、rvoxelmap、super_lio、dlio、se3_lio | `roslaunch launch/hesai/${ALGO}.launch bag_path:=$BAG rviz:=false` |
| 离线 binary | faster_lio | `run_mapping_offline --bag_file ... --bag_start_sec ...` |
| `rosbag:=` | bievr | 额外 `LD_LIBRARY_PATH`（Ceres） |
| `is_read_bag` | ff_lins | `bag_path` + `is_read_bag:=true` + 本仓 config |

CPU 亲和：

- 默认 `--cpus 0` → `taskset -c 0`
- `--cpus none` → 不绑核，仍保持 `*_NUM_THREADS=1`（FF-LINS 推荐）

### 2.10 编译与冒烟

```bash
export LIO_WS=/path/to/LIO
source /opt/ros/noetic/setup.bash
cd "$LIO_WS"
# 按需：
# bash scripts/00_clone.sh
# bash scripts/01_strip_livox_and_mp.sh
catkin build <pkg> --cmake-args -DCMAKE_BUILD_TYPE=Release   # se3 加 -DLIDAR_TYPE=hesai
source devel/setup.bash

# 短窗冒烟
bash scripts/run_one.sh --algo <algo> --bag "$BAG" --start-sec 15 --max-sec 10 \
  --cpus 0 --save-clouds 1 --out /tmp/<algo>_smoke
```

检查：

- `run.log` 有 `[Frame Time]`，最好有重力初始化日志（如 `gravity aligned`）
- `summary.json` 有 `n_frames_timing`
- 云目录有 `cloud_merged.txt`，且点数/体积合理（稠密而非特征云）
- RViz / 离线云地面大致水平（重力对齐）

### 2.11 文档

- `README.md`：在线 launch 列表 + 特殊依赖说明
- 本文件「已接入一览」表补一行
- 若有坐标系 / 死锁等专项坑，写到 `gdut_kyle_lio_stars.md` §4.x 或本文件「常见坑」

---

## 3. 共享基础设施

| 路径 | 作用 |
|------|------|
| `configs/hesai/common.yaml` | 话题与 FLU 外参真值源 |
| `include/offline_bag_feed.hpp` | 离线 bag + 时间窗 |
| `include/tbb_thread_limit.hpp` | 限制 TBB 并行度 |
| `scripts/run_one.sh` | 单次评测编排（monitor + cloud saver + 汇总） |
| `scripts/eval_hesai_1thread.sh` | 固定窗批量评测（默认 15s + 140s） |
| `scripts/parse_timing.py` | 解析 `[Frame Time]` → `timing.json` |
| `scripts/monitor_resources.py` | CPU / RSS → `resources.csv` |
| `src/lio_cloud_saver/` | C++ 攒帧写 PCL ASCII（优先于 Python） |

稠密云要求：

- 发布的是**世界系、尽量未过度降采样**的点（匹配用的体素云不够）
- FF-LINS：`/cloud_registered` 为每帧全分辨率去畸变世界系云；`/lidar/current` 为降采样可视化

---

## 4. 已接入算法一览

| algo key | 源码路径 / 包名 | Launch | Config | 云话题 | 离线方式 | 备注 |
|----------|-----------------|--------|--------|--------|----------|------|
| faster_lio | `src/faster-lio` | 评测用 binary；在线 `faster_lio_online.launch` | `faster_lio.yaml` | `/cloud_registered` | `run_mapping_offline` | livox 子目录禁用 |
| fast_lio | `src/FAST_LIO` | `fast_lio.launch` | `fast_lio.yaml`（`lidar_type: 5`） | `/cloud_registered` | `offline_bag_feed` | |
| point_lio | `src/Point-LIO` | `point_lio.launch` | `point_lio.yaml` | `/cloud_registered` | 同上 | |
| pv_lio | `src/PV-LIO` | `pv_lio.launch` | `pv_lio.yaml` | `/cloud_registered` | 同上 | 体素参数常作对照 |
| akf_lio | `src/AKF-LIO` | `akf_lio.launch` | `akf_lio.yaml` | `/cloud_reg_world` | 同上 | |
| voxel_map_plus | `src/VoxelMapPlus_Public` | `voxel_map_plus.launch` | `voxel_map_plus.yaml` | `/cloud_registered_surf` | 同上 | |
| rvoxelmap | `src/R-VoxelMap` | `rvoxelmap.launch` | `rvoxelmap.yaml`（`lidar_type: 6`） | `/rvoxelmap/cloud_registered` | 同上 | launch 带 ns |
| super_lio | `src/super_lio` (+ `basic`) | `super_lio.launch` | `super_lio.yaml`（`lidar_type: 2`） | `/lio/cloud_world` | 同上 | ros1 分支扁平化 |
| dlio | `src/direct_lidar_inertial_odometry` | `dlio.launch` | `dlio.yaml` + `dlio_params.yaml` | `/robot/dlio/odom_node/pointcloud/deskewed` | 同上 | |
| bievr | `src/BIEVR-LIO` | `bievr.launch` / `_online` | `bievr_sensor.yaml` + `bievr_params.yaml` | `/bievr_lio/points/registered` | `rosbag:=` | 需本机 `libceres.so.4` 路径 |
| ff_lins | `src/FF-LINS` | `ff_lins.launch` | `ff_lins.yaml` | `/cloud_registered` | 自带 bag reader | IMU FLU→FRD；评测 `--cpus none`；见 §专项 |
| se3_lio | `src/se3-lio/ros` | `se3_lio.launch` | `se3_lio.yaml` | `/local/cloud_registered` | `offline_bag_feed` | `-DLIDAR_TYPE=hesai`；云用 `raw_lidar` |

未接入：

- `rko_lio`：仅有 `configs/hesai/rko_lio.yaml` + `third_party`，`run_one` 跳过（conda 依赖）
- `lightning-lm`：上游 ROS2 + 私有依赖，本 Noetic 仓不纳入

---

## 5. 常见坑

1. **`lidar_type` 抄错**  
   同是 Hesai，FAST-LIO 可能是 `5`，PV-LIO/FF-LINS 是 `4`，R-VoxelMap 是 `6`，Super-LIO 是 `2`。必须查该包枚举。

2. **外参方向 / 四元数顺序**  
   有的包要 `T_imu_lidar`，有的要 `T_lidar_imu`；四元数有 `xyzw` 与 `wxyz`。对齐 `common.yaml` 后用短窗看轨迹是否翻转。

3. **IMU 坐标系**  
   本仓 bag 为 ROS FLU。若上游强制 FRD（FF-LINS），必须在回调里改符号，并同步变换外参。

4. **重力对齐未接通**  
   上游有 `getInitGrav` / `IMU_init` 却未写入初值 → 地图整体倾斜。静止段要够长；`g` 符号与 IMU 轴一致。验收：地面近似水平（§2.5）。

5. **只发了匹配用降采样云**  
   `dense_publish_en=false` 或发布 `feats_down` / voxel match cloud → `cloud_merged.txt` 只有几 MB、点数远少于同窗其它算法。应发 undistort/`raw_lidar` 世界系云（§2.6）。

6. **单核 + TBB 异步**  
   `taskset -c 0` 或 `TBB_NUM_THREADS=1` 时，`task_group::run` / 异步 ikd 可能永不执行 → 死锁或 map cost 飙升。改为同步，或该算法评测用 `--cpus none`。

7. **Launch 不退出**  
   主节点结束后若仍有 `static_tf` / RViz，`run_one` 的 `wait` 会挂死。主节点 `required="true"` 或评测不启多余节点。

8. **存云为空**  
   关了 dense/viz 发布、话题名未登记到 cloud saver、或节点未 `advertise`。先 `rostopic hz` 再对表。

9. **Ceres / 私有 .so**  
   BIEVR 等需在 `run_one` / shell 里补 `LD_LIBRARY_PATH`。

10. **在线 Frame Time ≫ 离线**  
    常因 RViz + 可视化点云抢核；对比评测请 `rviz:=false`。

---

## 6. 专项算法补丁摘要

### 6.1 FF-LINS

- 克隆：`git archive`（避免加密工作区）
- `DISABLE_LIVOX`；`fusion.cc` IMU y/z 取反（FLU→FRD）
- FGO 后地图/可视化同步；ikd 同步分配/释放
- `main.cc` 尊重 `TBB_NUM_THREADS`
- 配置：`is_use_visualization: true`，`point_filter_num: 10`，外参估计关闭；稠密云 **`/cloud_registered`**
- Launch：`required="true"`；评测：`--cpus none`

### 6.2 SE3-LIO

- catkin 包在 `src/se3-lio/ros/`；子目录 ros1/ros2 `CATKIN_IGNORE`
- 编译：`-DLIDAR_TYPE=hesai`
- 接入 `offline_bag_feed`；`[Frame Time]`
- **重力对齐**：调用已有 `getInitGrav()`，初值 `R_align` + `grav=(0,0,-9.81)`（`state_predict.cpp`）
- **稠密云**：`/local/cloud_registered` 发 **`raw_lidar`**（不要用匹配降采样 `lidar`）
- 体素参数对齐 `pv_lio`

---

## 7. 最小 Diff 模板（新算法）

假设 algo key = `foo_lio`：

```text
scripts/00_clone.sh                          # clone → src/Foo-LIO
scripts/01_strip_livox_and_mp.sh             # 如需要
src/Foo-LIO/...                              # offline_bag_feed + [Frame Time]
                                             # + 重力对齐接通 + 稠密 world 云发布
configs/hesai/foo_lio.yaml                   # dense_publish_en / gravity 相关
launch/hesai/foo_lio.launch
scripts/run_one.sh                           # case + help
scripts/eval_hesai_1thread.sh                # ALGOS+=
scripts/smoke_all.sh / benchmark_all.sh
scripts/save_clouds.py                       # topic
src/lio_cloud_saver/src/save_clouds_node.cpp # topic
README.md / docs/algo_adaptation_guide.md    # 登记
```

冒烟通过后再跑：

```bash
$LIO_WS/scripts/eval_hesai_1thread.sh "$BAG"   # 或 ALGOS=foo_lio 单跑
```
