# ROS 2 小车地图构建与自主导航

## 1. 实验任务

依据《智能小车地图构建与自主导航实现》和《实验参考步骤》，在真实小车上实现二维建图、指定目标导航和临时障碍避让，输出地图、规划路径和实车轨迹。Ptolemy II 仿真另行合并，其 10 × 10 cm 车体设定与实车尺寸分别记录。过程证据见 [ROS 小车实验记录](ROS小车实验记录.md)。

## 2. 原厂方案与实车参数

基线沿用厂家 ROS 2 算法链，仓库版本加入脚本、显示和调参适配。实车采用普通四轮底盘，导航使用 2D 雷达、轮式里程计和 IMU。

| 环节 | 代码入口及作用 |
|---|---|
| 感知与通信 | `start_agent.sh` 启动 micro-ROS Agent，ESP32 通过 UDP 8090 交换数据。ROS 域为 20，控制板上传 `/scan`、`/odom_raw` 和 `/imu`，接收 `/cmd_vel`。 |
| 里程计与 TF | `yahboomcar_bringup_launch.py` 启动 IMU 滤波和 EKF。EKF 融合轮速里程计与 IMU 输出 `/odom`，提供 `odom→base_footprint`。静态 TF 连接车体、雷达和 IMU。 |
| 建图 | `map_gmapping_launch.py` 用 GMapping 将扫描和运动估计转成二维占据栅格，保存为 YAML 和 PGM。建图时由 GMapping 提供地图到里程计的变换。 |
| 定位与导航 | `navigation_dwb_launch.py` 加载地图与 Nav2。AMCL 用初始位姿、里程计及雷达估计 `map→odom`。NavFn 生成全局路径，DWB 对候选速度轨迹评分，速度平滑器将指令送往小车。默认行为树定期重规划，失败时可能触发 Spin。 |

实车按前后 **30 cm**、左右 **20 cm** 估算。复现基准的圆形半径为 **0.22 m**，直径为 44 cm。这个碰撞模型比实际车宽更大；0.55 m 的膨胀半径用于给障碍物周围栅格分配代价。代价地图栅格为 0.05 m，局部和全局更新分别为 5 Hz、1 Hz，DWB 控制频率为 20 Hz。DWB 配置的前进速度上限为 0.30 m/s，平滑器上限为 0.26 m/s。厘米级真实轮廓、有效轮径与轮距、编码器尺度、雷达安装角和电机死区应分开核实。当前 0.25 m 的雷达障碍标记下限也要纳入近距离测试。

## 3. 基线结果与改进方案

已跑通雷达通信、地图保存与 Nav2 规划。旧图有离散障碍杂点，部分目标出现规划失败和旋转恢复。实车也出现过相似位置误停、偏离建图范围及障碍变化后响应较慢。无障碍、临时放入障碍、移除障碍三个工况均已拍摄。报告用视频关键截图展示运行结果，结合定位、规划和代价地图代码解释现象，有时间或距离数据时再补充。

| 改进方向 | 可对照的实现 |
|---|---|
| 地图与车体模型 | 对比原始图与保守去噪副本。保留真实小障碍与未知区域，核对 30 × 20 cm 轮廓及控制器实际碰撞检查方式。 |
| 定位与里程计 | 先校准直行和转向，用实地标记区分里程计漂移、AMCL 错配与规划替代终点。再评估 2D 多候选扫描匹配、跨帧验证和低置信度停车。 |
| 重规划与避障 | 先测代价地图更新、清障、规划和控制延迟，再单独评估更快的重规划、Collision Monitor 和适合差速底盘的 MPPI。独立减速停车与重新绕行分别计分。 |

## 4. 基线核心代码解读

以下分析以 `c6c491c` 的 baseline 为准，算法主体来自依赖包，本仓库的 launch 和 YAML 负责把它们接起来。

- **建图。** `map_gmapping_launch.py::generate_launch_description()` 启动 GMapping，设置 TF 和参数。扫描到达时，GMapping 用里程计预测粒子运动，再用扫描与已有地图的匹配修正位姿并更新占据栅格。`linearUpdate`、`angularUpdate`、`temporalUpdate` 控制处理时机。单次误读、运动中的匹配偏差或动态物体都可能留下杂点。
- **里程计与定位。** `yahboomcar_bringup_launch.py::generate_launch_description()` 加载厂家 EKF 的 `odom0_config` 与 `imu0_config`。基线同时融合轮式位姿和轮式速度，航向还叠加 IMU 的相对航向。轮式积分位姿与速度来自同一套编码器，误差可能相关。AMCL 用粒子运动模型传播先验，再用 `likelihood_field` 给整帧观测评分。相似场景可能得到相近权重，里程计偏移也会影响粒子的搜索范围。
- **路径与速度。** 默认行为树的 `RateController` 周期调用 `ComputePathToPose`，NavFn 用 Dijkstra 搜索全局代价地图。`FollowPath` 将路径交给 DWB，DWB 采样候选速度，用 `BaseObstacle`、`PathAlign` 等评分。若连续失败，行为树可能执行清图、旋转、等待及倒退。默认 1 Hz 的请求周期和全局代价地图 1 Hz 的更新会在障碍变化时分别引入等待。

## 5. 优化实现与基线对照

| 问题 | 基线代码及原因假设 | 优化分支的实现及预期 |
|---|---|---|
| 地图伪障碍 | `save_map.sh` 原样保存 GMapping 栅格，运行时 22 cm 圆形模型会进一步压缩可通行空间。 | `clean_map.py` 用 8 邻域连通域识别小斑点，仅处理四周均为已知空闲的微小占据块。启动时生成地图副本。全局和局部代价地图使用 30 × 20 cm 矩形并加 1 cm 边距。实时 `ScanFilter.filter_scan()` 按车体几何剔除自车回波，使车壳以外的近距离障碍仍可进入障碍层。 |
| 相似位置误停 | 基线 AMCL 在相似地点可能错配，规划容差也可能使实际路径终点偏离目标。 | 启动时多候选全图匹配；行驶中围绕里程计预测做局部距离场优化，每帧限制修正幅度并检查端点支持率。NavFn 终点容差收紧到 0.10 m。 |
| 超出已建图空间 | 可能包含轮式漂移与全局定位误差，且 `allow_unknown: true` 确实允许路径穿过未知栅格。 | EKF 使用轮式前向速度及轮式和 IMU 的角速度，减少同源位姿和速度重复融合。NavFn 禁止搜索未知区域；此设置约束全局路线，实际车位仍依赖定位。 |
| 路径更新慢 | 默认行为树每秒一次，且失败可能进入耗时的 Spin 或 BackUp。 | 全局障碍层将实时雷达标记和清除结果以 8 Hz 更新到代价地图。行为树以 8 Hz 检查剩余路径，路径失效或目标改变时请求 NavFn A* 重算。有效路径也按 0.5 秒定时刷新，使障碍移除后的短路有机会重新入选。 |
| 动态障碍响应慢 | DWB 依赖代价地图，基线没有独立的雷达停车通路。 | 差速 MPPI 预测约 1.8 秒轨迹并检查矩形轮廓；局部代价地图提高到 10 Hz，利用有效无穷距离射线清障。平滑后的速度经 Collision Monitor 再到 `/cmd_vel`，近障可直接减速或停车，绕行仍由规划控制完成。 |

运行顺序为 `./scripts/build.sh`，然后用 `./scripts/start_navigation.sh maps/test_room_v3.yaml`。地图预处理使用当前虚拟机已有的 Python OpenCV、NumPy、SciPy 与 PyYAML。优化分支实车效果待用已有三个基线视频与最终运行视频对照填写。

## 6. 参考方案与取舍

静止时用三帧扫描初始化，在相似候选难以区分时保留 RViz 手动入口。行驶时 `field_tracker.py` 根据扫描时刻的 TF 取得里程计预测和雷达外参，在两层距离场上依次优化二维位姿。残差包含雷达端点到障碍的距离及偏离预测的代价，采用稳健损失降低离群点影响。通过匹配的位姿用于更新 `map→odom`；超过 0.6 秒缺少有效匹配时，导航速度通路输出零速度。若全局初值错在局部观测也相似的位置，该判据仍可能接受错误匹配。

- T-DT 的导航组件将搜索、路径简化、安全走廊及多项式轨迹优化组合起来。可借鉴其规划与平滑分层设计，先对比 NavFn 的 A* 选项及路径平滑，再决定是否引入求解器。需要验证轨迹在本车转弯约束下可跟踪。[tdt-nav-kit](https://github.com/T-DT-Algorithm-2026/tdt-nav-kit)
- z-localization 使用 Livox Mid-360 的三维点云与 IMU。可借鉴对动态残影的处理和先检索、再配准的重定位结构，在本车上分别评估 2D 占据图清理和多候选扫描匹配。[z-localization](https://github.com/mozihe/z-localization)
- Generalized-ICP 是 Segal 等人在 RSS 2009 提出的局部配准方法。可作为扫描配准的参考，仍需检验相似地点歧义、初值和退化场景。[Generalized-ICP](https://www.roboticsproceedings.org/rss05/p21.html)
- Collision Monitor 可直接使用传感器数据触发减速或停车；MPPI 用预测轨迹优化局部控制。两者先核对本机 Humble 的组件和参数，再按实车延迟比较。[Collision Monitor](https://docs.nav2.org/configuration/packages/configuring-collision-monitor.html)、[MPPI](https://docs.nav2.org/configuration/packages/configuring-mppic.html)
- KISS-ICP（2023）的稳健配准提供离群观测处理的参考。本车实现使用固定二维栅格距离场与 soft-L1 损失。[KISS-ICP](https://arxiv.org/abs/2209.15397)
- MDF-ALC-SLAM（2026）的二维多分辨率距离场前端与本车传感器和算力条件相符。本实验针对已有地图实现两层距离场跟踪；论文中的关键帧管理、回环和建图后端不属于本次实现范围。[原论文](https://www.mdpi.com/2076-3417/16/21/10726)
- Mersch 等（2023）使用序列点云的运动分割来维护动态环境地图。实际实现采用二维占据图连通域与已知空闲邻域作为轻量近似，实时障碍走独立传感器通路。[Building Volumetric Beliefs for Dynamic Environments](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/mersch2023ral.pdf)
- 本次直接集成 Nav2 的差速 MPPI 实现。预测动作序列的设计来自 Williams 等的路径积分控制，其现成 ROS 2 接口能保留全局规划和底盘通信架构。[Model Predictive Path Integral Control](https://doi.org/10.2514/1.G001921)

### 实验分支 · 横穿障碍物的提前让行

上一版的全局 A* 根据雷达已经观测到的障碍重新选路。对于横穿者，即使此刻前方通畅，小车也可能在下一秒和它同时进入同一处空间。实验分支在定位速度门控与 Collision Monitor 之间增加预测节点，继续使用同一张地图和二维雷达。

`motion_prediction.py` 从 3 m 内的相邻激光点提取紧凑点簇，用扫描时刻的 TF 将中心转换到 odom 坐标系，以补偿车体运动。在距离和尺寸约束下逐帧关联中心，对速度做平滑。连续观测支持运动判断后，将目标按匀速外推，将小车按当前差速指令沿直线或圆弧外推，每隔 0.1 s 比较一次双方占据范围，覆盖未来 1.5 s。`predictive_yield.py` 遇到预测冲突发零速，冲突消失至少 0.25 s 后放行上游指令。预测线只供观察，全局规划继续使用实测占据。

该设计适合横穿后离开的紧凑障碍。突然转向、遮挡、两目标交会和长墙边缘都可能造成漏判或误停。当前动作是让行，主动选取绕过移动物体的时空轨迹仍待探索。离线合成扫描覆盖横穿、远离、静止物体和扫描首尾跨界，实车提前量与误停情况待测。
