# Yahboom 小车：激光雷达导航 Baseline 命令清单

这份文档用于逐个终端跑通最基础的闭环：

`小车传感器 → 建图 → 保存地图 → AMCL 定位 → NavFn 全局规划 → DWB 局部规划/动态避障 → /cmd_vel → 小车`

当前 baseline 只使用二维激光雷达、轮式里程计和 IMU，不使用相机图像。启动 `yahboomcar_bringup` 后，相机俯仰舵机会持续保持在 `-80°`。

## 0. 每个新终端都先执行

```bash
source /home/yahboom/yahboom-nav/scripts/common.sh
```

注意：不要在 source ROS 之前执行 `set -u`，否则可能出现 `AMENT_TRACE_SETUP_FILES: 未绑定的变量`。

## 1. 连接检查

打开终端 1，启动 micro-ROS Agent：

```bash
sudo bash /home/yahboom/start_agent_computer.sh
```

保持此终端运行。看到类似下面的信息说明 Agent 已监听：

```text
running... port: 8090
```

打开终端 2，执行第 0 节的环境命令，然后检查小车：

```bash
ping -c 4 192.168.191.253
ros2 topic list
ros2 topic hz /scan
ros2 topic hz /odom_raw
```

至少应看到：

```text
/scan
/odom_raw
/imu
/cmd_vel
```

如果话题没有出现，优先检查小车和虚拟机是否仍连接同一个热点、虚拟机 IP 是否变化，以及 Agent 配置的目标 IP 和端口 `8090` 是否正确。

---

# 第一阶段：建图并保存

建图时不要同时启动 Nav2 导航，也不要运行其他向 `/cmd_vel` 发布速度的避障程序。

## 2. 启动底盘状态估计和机器人模型

打开终端 3，执行第 0 节的环境命令，然后运行：

```bash
ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py
```

该命令会启动机器人模型、IMU 滤波、EKF，并让相机保持低头。

## 3. 启动 GMapping

打开终端 4，执行第 0 节的环境命令，然后运行：

```bash
ros2 launch yahboomcar_nav map_gmapping_launch.py
```

## 4. 启动 RViz

打开终端 5，执行第 0 节的环境命令，然后运行：

```bash
ros2 launch yahboomcar_nav display_launch.py
```

在 RViz 中确认：

- Fixed Frame 使用 `map`。
- LaserScan 的 Topic 是 `/scan`。
- 能看到激光点、机器人模型和逐渐生成的栅格地图。

## 5. 遥控小车完成建图

先把小车放到地面，清空运动区域。打开终端 6，执行第 0 节的环境命令，然后运行：

```bash
ros2 run yahboomcar_bringup hold_to_drive
```

控制窗口中按住 `W/S/A/D` 或方向键移动，松开移动键立即停车；`K`或空格始终立即停车。窗口失焦或关闭时也会自动发布零速度。

缓慢走遍需要导航的区域：

- 低速前进，避免急转和打滑。
- 让雷达反复看到已有墙角和固定物体，有助于降低地图漂移。
- 回到起点附近，再检查墙体是否基本重合。
- 不要让 USB 线、人员或临时物品长期挡住雷达。

紧急停车可在任意已加载环境的终端执行：

```bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

## 6. 保存地图

地图满意后，保持 GMapping 运行。打开终端 7，执行第 0 节的环境命令，然后运行：

```bash
ros2 run nav2_map_server map_saver_cli \
  -f /home/yahboom/yahboom-nav/maps/baseline_map
```

确认生成两个文件：

```bash
ls -lh /home/yahboom/yahboom-nav/maps/baseline_map.*
```

预期文件为：

```text
baseline_map.pgm
baseline_map.yaml
```

保存完成后，用 `Ctrl+C` 依次停止遥控、RViz、GMapping 和 bringup；Agent 可以继续运行。

---

# 第二阶段：加载地图并自主导航

导航阶段不再运行 GMapping。AMCL 会在已经保存的地图中定位。

## 7. 再次启动底盘状态估计和机器人模型

打开终端 3，执行第 0 节的环境命令，然后运行：

```bash
ros2 launch yahboomcar_bringup yahboomcar_bringup_launch.py
```

## 8. 启动 baseline Nav2

打开终端 4，执行第 0 节的环境命令，然后运行：

```bash
ros2 launch yahboomcar_nav navigation_dwb_launch.py \
  maps:=/home/yahboom/yahboom-nav/maps/baseline_map.yaml
```

该 launch 使用：

- AMCL：在已有地图中定位。
- NavFn：计算全局路径。
- DWB：生成局部运动轨迹。
- Global/Local Costmap：把地图和 `/scan` 障碍物转换为代价地图。
- Nav2 行为树：负责重规划和恢复行为。

## 9. 启动 RViz 并初始化定位

打开终端 5，执行第 0 节的环境命令，然后运行：

```bash
ros2 launch yahboomcar_nav display_launch.py
```

在 RViz 中按顺序操作：

1. 将 Fixed Frame 设为 `map`。
2. 点击 **2D Pose Estimate**。
3. 在地图上小车的真实位置按下鼠标，并沿小车车头方向拖动后松开。
4. 观察激光点是否与地图墙体重合；若不重合，重新设置初始位姿。
5. 点击 **Nav2 Goal**（某些 RViz 版本显示为 **2D Goal Pose**）。
6. 在可通行区域设置目标位置和朝向。

第一次测试应把小车放在开阔地面、目标设在 0.5～1 米内，并随时准备断电或发送零速度。

## 10. 验证自主避障

导航过程中，在路线前方放置一个雷达能够稳定扫描到的较大物体，例如纸箱。不要用很细、很低或透明的物体做首次测试。

观察：

```bash
ros2 topic echo /cmd_vel
```

在 RViz 中同时观察 Local Costmap。新障碍应进入局部代价地图，DWB 随后减速、绕行或停止；如果局部路径失败，Nav2 会尝试重新规划或执行恢复行为。

这里的避障已经包含在 Nav2 中。不要同时运行 `laser_Avoidance.py` 或其他 `/cmd_vel` 发布节点，否则多个节点会争夺底盘控制权。

## 11. 常用诊断命令

```bash
# 节点和话题
ros2 node list
ros2 topic list

# 传感器频率
ros2 topic hz /scan
ros2 topic hz /odom_raw
ros2 topic hz /imu

# 查看谁在发布速度，正常导航时应重点核查是否存在额外发布者
ros2 topic info /cmd_vel --verbose

# 检查 map -> odom -> base_link -> laser_frame TF
ros2 run tf2_ros tf2_echo map base_link
ros2 run tf2_ros tf2_echo base_link laser_frame

# Nav2 生命周期状态
ros2 lifecycle get /amcl
ros2 lifecycle get /controller_server
ros2 lifecycle get /planner_server
```

## 12. 最小成功标准

完成下面这些项目，即认为 baseline 闭环已经跑通：

1. `/scan`、`/odom_raw` 和 `/imu` 持续更新。
2. GMapping 能生成地图，并成功保存 `.pgm` 和 `.yaml`。
3. 导航时 AMCL 的激光点能与地图基本重合。
4. RViz 设置目标后能生成全局路径，小车能够自动行驶。
5. 路线上新增纸箱后，小车能减速、停止或绕行，且不会撞上障碍。
6. 障碍移除后，小车能够重新规划并继续前往目标。

完成这套 baseline 后，再依次替换 SLAM、全局规划器和局部控制器，才能公平比较 SLAM Toolbox、Smac Planner、MPPI 或 `tdt-nav-kit` 的效果。
