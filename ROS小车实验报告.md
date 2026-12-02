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

## 4. 参考方案与取舍

- T-DT 的导航组件将搜索、路径简化、安全走廊及多项式轨迹优化组合起来。可借鉴其规划与平滑分层设计，先对比 NavFn 的 A* 选项及路径平滑，再决定是否引入求解器。需要验证轨迹在本车转弯约束下可跟踪。[tdt-nav-kit](https://github.com/T-DT-Algorithm-2026/tdt-nav-kit)
- z-localization 使用 Livox Mid-360 的三维点云与 IMU。可借鉴对动态残影的处理和先检索、再配准的重定位结构，在本车上分别评估 2D 占据图清理和多候选扫描匹配。[z-localization](https://github.com/mozihe/z-localization)
- Generalized-ICP 是 Segal 等人在 RSS 2009 提出的局部配准方法。可作为扫描配准的参考，仍需检验相似地点歧义、初值和退化场景。[Generalized-ICP](https://www.roboticsproceedings.org/rss05/p21.html)
- Collision Monitor 可直接使用传感器数据触发减速或停车；MPPI 用预测轨迹优化局部控制。两者先核对本机 Humble 的组件和参数，再按实车延迟比较。[Collision Monitor](https://docs.nav2.org/configuration/packages/configuring-collision-monitor.html)、[MPPI](https://docs.nav2.org/configuration/packages/configuring-mppic.html)
