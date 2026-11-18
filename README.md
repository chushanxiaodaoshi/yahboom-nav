# yahboom-nav

Yahboom MicroROS 小车的二维激光导航研究仓库。当前首个可运行版本是：

`GMapping → 保存地图 → AMCL → NavFn → DWB + Nav2 Costmap → /cmd_vel`

相机图像不参与定位或避障；bringup 会持续将相机俯仰舵机保持在 `-80°`。

## 当前虚拟机直接运行

```bash
cd /home/yahboom/yahboom-nav
./scripts/build.sh
```

建图：

```bash
./scripts/start_mapping.sh
```

另开终端保存地图：

```bash
cd /home/yahboom/yahboom-nav
./scripts/save_map.sh my_room
```

导航（不传地图时使用仓库自带的 smoke-test 地图）：

```bash
cd /home/yahboom/yahboom-nav
./scripts/start_navigation.sh
```

使用新地图：

```bash
./scripts/start_navigation.sh /home/yahboom/yahboom-nav/maps/my_room.yaml
```

## 记录baseline实验

导航启动后，另开终端录制一轮完整实验：

```bash
cd /home/yahboom/yahboom-nav
./scripts/record_navigation.sh baseline_room1 \
  /home/yahboom/yahboom-nav/maps/my_room.yaml
```

完成目标后按 `Ctrl+C`。记录位于 `bags/时间_标签/`，包含rosbag、Git版本、导航参数、地图副本和实验笔记模板。`bags/`不会进入Git。

默认不录制体积较大的Costmap；排查避障细节时可开启：

```bash
RECORD_COSTMAPS=1 ./scripts/record_navigation.sh baseline_obstacle_test \
  /home/yahboom/yahboom-nav/maps/my_room.yaml
```

baseline与后续分支应使用相同起点、目标点、障碍物位置和记录脚本，才能进行有效对比。

现场运行优先看 [BASELINE_QUICKSTART.md](BASELINE_QUICKSTART.md)，完整逐终端命令和诊断方法见 [BASELINE_NAVIGATION_COMMANDS.md](BASELINE_NAVIGATION_COMMANDS.md)。

## 仓库边界

仓库只保留导航闭环直接需要的源码、参数、URDF、脚本和一份验证地图。`build/`、`install/`、`log/`、运行生成地图、相机视觉、多车和网页控制均不纳入版本管理。

当前 VM 已安装的 `imu_tools`、GMapping、`robot_localization` 和 Nav2 被视作系统依赖。`scripts/common.sh` 先加载这些依赖，再加载本仓库，确保仓库版本覆盖出厂工作空间中的同名包。

## 研究分支建议

- `main`：始终保持实车可运行。
- `feature/slam-toolbox`：替换建图组件。
- `feature/smac-mppi`：替换规划器和控制器。
- `feature/tdt-planner`：封装 tdt-nav-kit。
