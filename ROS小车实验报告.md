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
| 相似位置误停 | AMCL 的相似扫描歧义与 NavFn 的 0.50 m 终点容差都可能表现为停错位置。 | AMCL 改用 `likelihood_field_prob` 并开启 beam skipping，提高取样束数、降低位姿更新门槛；NavFn 容差收紧到 0.10 m。改善异常束干扰及终点替代范围；几何对称时仍需要正确初始位姿。 |
| 超出已建图空间 | 可能包含轮式漂移与全局定位误差，且 `allow_unknown: true` 确实允许路径穿过未知栅格。 | EKF 使用轮式前向速度及轮式和 IMU 的角速度，减少同源位姿和速度重复融合。NavFn 禁止搜索未知区域；此设置约束全局路线，实际车位仍依赖定位。 |
| 路径更新慢 | 默认行为树每秒一次，且失败可能进入耗时的 Spin 或 BackUp。 | `navigate_fast.xml` 把重规划频率提高到 4 Hz，遇到失败短等待重试，全局代价地图提高到 5 Hz，NavFn 使用 A* 启发式搜索。 |
| 动态障碍响应慢 | DWB 依赖代价地图，基线没有独立的雷达停车通路。 | 差速 MPPI 预测约 1.8 秒轨迹并检查矩形轮廓；局部代价地图提高到 10 Hz，利用有效无穷距离射线清障。平滑后的速度经 Collision Monitor 再到 `/cmd_vel`，近障可直接减速或停车，绕行仍由规划控制完成。 |

运行顺序为 `./scripts/build.sh`，然后用 `./scripts/start_navigation.sh maps/test_room_v3.yaml`。地图预处理使用当前虚拟机已有的 Python OpenCV、NumPy、SciPy 与 PyYAML。优化分支实车效果待用已有三个基线视频与最终运行视频对照填写。

## 6. 参考方案与取舍

相似地点误定位进一步采用静止时的二维全图匹配。新增的 `MapMatcher.match()` 以地图障碍的距离场评价雷达端点，对已知空闲区和 24 个航向先粗搜，再对分散的 12 个候选局部细搜。三帧观测都要支持最佳候选，且与其它位置或朝向的得分有足够差距才向 AMCL 发布初始位姿。相同视角的多帧可以减少偶然读数影响，完全对称的环境仍需人工指定位置。这个模块用于启动和停车后的重新定位，行驶中的连续跟踪仍由 AMCL 完成。

- T-DT 的导航组件将搜索、路径简化、安全走廊及多项式轨迹优化组合起来。可借鉴其规划与平滑分层设计，先对比 NavFn 的 A* 选项及路径平滑，再决定是否引入求解器。需要验证轨迹在本车转弯约束下可跟踪。[tdt-nav-kit](https://github.com/T-DT-Algorithm-2026/tdt-nav-kit)
- z-localization 使用 Livox Mid-360 的三维点云与 IMU。可借鉴对动态残影的处理和先检索、再配准的重定位结构，在本车上分别评估 2D 占据图清理和多候选扫描匹配。[z-localization](https://github.com/mozihe/z-localization)
- Generalized-ICP 是 Segal 等人在 RSS 2009 提出的局部配准方法。可作为扫描配准的参考，仍需检验相似地点歧义、初值和退化场景。[Generalized-ICP](https://www.roboticsproceedings.org/rss05/p21.html)
- Collision Monitor 可直接使用传感器数据触发减速或停车；MPPI 用预测轨迹优化局部控制。两者先核对本机 Humble 的组件和参数，再按实车延迟比较。[Collision Monitor](https://docs.nav2.org/configuration/packages/configuring-collision-monitor.html)、[MPPI](https://docs.nav2.org/configuration/packages/configuring-mppic.html)
- KISS-ICP（2023）通过自适应匹配距离和稳健核改善三维激光里程计。本车保留原来的二维定位接口，吸收按观测一致性抑制异常的思路，实际使用 AMCL 的束跳过。[KISS-ICP](https://arxiv.org/abs/2209.15397)
- Mersch 等（2023）使用序列点云的运动分割来维护动态环境地图。实际实现采用二维占据图连通域与已知空闲邻域作为轻量近似，实时障碍走独立传感器通路。[Building Volumetric Beliefs for Dynamic Environments](https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/mersch2023ral.pdf)
- 本次直接集成 Nav2 的差速 MPPI 实现。预测动作序列的设计来自 Williams 等的路径积分控制，其现成 ROS 2 接口能保留全局规划和底盘通信架构。[Model Predictive Path Integral Control](https://doi.org/10.2514/1.G001921)
