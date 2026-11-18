# Baseline 实车运行快速指南

当前闭环：

```text
GMapping 建图 → 保存地图 → AMCL 定位 → NavFn 全局规划
→ DWB 局部控制与激光避障 → /cmd_vel → 小车
```

导航只使用二维激光雷达、轮式里程计和 IMU，不使用相机图像。启动 bringup 后，相机会持续保持在 `-80°`。

## 1. 选择测试场地

第一次建议使用 `3×3 m` 至 `5×5 m` 的室内区域：

- 地面平整，手机热点信号稳定。
- 有墙角、柜子或高于雷达扫描面的纸箱。
- 通道宽度最好大于 `0.8 m`。
- 清走电线、塑料袋和容易缠住车轮的物体。
- 避免大面积玻璃、强烈阳光和人员持续走动。

## 2. 确认分支并构建

```bash
cd /home/yahboom/yahboom-nav
git switch baseline
./scripts/build.sh
```

成功时应看到：

```text
Summary: 3 packages finished
```

## 3. 检查实车连接

小车上电并接入与虚拟机相同的手机热点，然后执行：

```bash
cd /home/yahboom/yahboom-nav
./scripts/start_agent.sh
source ./scripts/common.sh
ros2 topic list
```

至少应看到：

```text
/scan
/odom_raw
/imu
/cmd_vel
```

检查雷达是否持续更新：

```bash
ros2 topic hz /scan
```

## 4. 建图

终端1：

```bash
cd /home/yahboom/yahboom-nav
./scripts/start_mapping.sh
```

脚本会启动Agent、机器人模型、IMU/EKF、GMapping和RViz。

RViz中确认：

- `Fixed Frame` 为 `map`。
- Map Topic为 `/map`。
- LaserScan Topic为 `/scan`。
- 能看到机器人、激光点和逐渐形成的栅格地图。

终端2启动键盘遥控：

```bash
source /home/yahboom/yahboom-nav/scripts/common.sh
ros2 run yahboomcar_bringup hold_to_drive
```

控制窗口打开后先点击窗口，使其获得键盘焦点：

```text
按住 W 或 ↑：前进
按住 S 或 ↓：后退
按住 A 或 ←：左转
按住 D 或 →：右转
松开移动键：立即停车
K 或空格：立即停车
```

控制窗口失去焦点或被关闭时也会发布零速度。

建图时：

1. 静止数秒，让传感器稳定。
2. 低速沿场地外围走一圈。
3. 再经过中间区域和固定障碍物。
4. 回到起点附近，让雷达重新看到原来的墙角。
5. 不要拿起小车改变位置。

合格地图应满足：墙体没有严重重影、轮廓基本闭合、回到起点后激光点仍与墙体重合。

## 5. 保存地图

保持建图程序运行，终端3执行：

```bash
cd /home/yahboom/yahboom-nav
./scripts/save_map.sh test_room
```

确认地图文件存在：

```bash
ls -lh /home/yahboom/yahboom-nav/maps/test_room.*
```

应生成：

```text
test_room.pgm
test_room.yaml
```

保存后在遥控窗口按 `K`，然后关闭控制窗口，并在建图终端按 `Ctrl+C`。

## 6. 启动导航

将小车放在地图覆盖区域内，最好靠近建图起点，并记住实际车头方向。

```bash
cd /home/yahboom/yahboom-nav
./scripts/start_navigation.sh \
  /home/yahboom/yahboom-nav/maps/test_room.yaml
```

RViz中按顺序操作：

1. 确认 `Fixed Frame` 为 `map`。
2. 点击 **2D Pose Estimate**。
3. 在小车实际位置按下鼠标，沿真实车头方向拖动后松开。
4. 等待激光点与地图墙体基本重合。
5. 点击 **Nav2 Goal** 或 **2D Goal Pose**。
6. 第一个目标设置在前方开阔区域，距离约 `0.5～1 m`。

只有激光点与地图基本重合后，才能发送导航目标。

## 7. 验证激光避障

普通导航成功后再测试避障：

1. 设置一个约 `1～2 m` 外的目标。
2. 小车开始导航后，在路径前方放置较大的纸箱。
3. 纸箱必须高于雷达扫描面，不要使用透明或很细的物体。
4. 观察纸箱是否出现在RViz的Local Costmap中。
5. 观察小车是否减速、停车或绕行。

不要同时运行其他发布 `/cmd_vel` 的避障脚本，否则会与Nav2争夺控制权。

## 8. 停车命令

需要保险停车时执行：

```bash
source /home/yahboom/yahboom-nav/scripts/common.sh
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}"
```

紧急情况下直接关闭小车电源。

## 9. Baseline 成功标准

- `/scan`、`/odom_raw` 和 `/imu` 持续更新。
- 可以生成并保存地图。
- AMCL定位时激光点能与地图基本重合。
- 小车能够到达简单目标。
- 路径前出现纸箱时能够停车或绕行。
- 导航结束后 `/cmd_vel` 回到零。

如果某一步失败，记录失败步骤、终端报错和RViz现象即可，不需要日常录制完整rosbag。

更完整的逐终端命令和诊断方法见 [BASELINE_NAVIGATION_COMMANDS.md](BASELINE_NAVIGATION_COMMANDS.md)。
