# yahboom-nav

Yahboom 四轮差速小车的 ROS 2 建图与自主导航程序。普通导航使用三帧激光扫描完成初始定位，行驶中用双分辨率距离场匹配点云。控制器根据前视点选择前进或倒车，用 PID 调整车身朝向。动态预测是单独的启动选项，默认关闭。

## 运行环境

实验使用 Ubuntu 22.04、ROS 2 Humble 和厂家虚拟机。以下命令都在本仓库根目录执行，每个新终端先进入该目录。解压到其他位置后，在新目录重新编译。

- `scripts/common.sh` 先加载 ROS 2，再依次加载厂家虚拟机中 `~/imu_ws`、`~/gmapping_ws` 和 `~/yahboomcar_ws` 的安装环境，最后加载本仓库。脚本中的路径按用户名 `yahboom` 设置。
- 系统需提供 Nav2、RViz 2、GMapping、IMU 互补滤波、robot_localization、xacro、colcon 及 Python 的 NumPy、SciPy、OpenCV、PyYAML、Tk 和 pytest。实车通信使用 Docker 镜像 `microros/micro-ros-agent:humble` 和 UDP 8090，默认 `ROS_DOMAIN_ID=20`。
- 若解压工具未保留 Linux 执行权限，先执行 `chmod +x scripts/*.sh`。

```bash
./scripts/build.sh
source scripts/common.sh
colcon list --base-paths src
```

## 建图与导航

先检查小车和虚拟机的网络设置。建图与导航分别启动，切换前先结束上一次运行的进程。建图时在第一个终端运行：

```bash
./scripts/start_mapping.sh
```

在第二个终端加载环境并启动按键遥控。按住 W、A、S、D 控制小车，松开按键停车。建图结束后关闭遥控，保持建图进程运行，再保存地图。

```bash
source scripts/common.sh
ros2 run yahboomcar_bringup hold_to_drive
./scripts/save_map.sh my_room
```

保存完成后结束建图。普通导航使用下面的命令。

```bash
./scripts/start_navigation.sh "$PWD/maps/my_room.yaml"
```

要复测移动障碍物横穿时的规划和让行，用下面的命令启动同一张地图。

```bash
DYNAMIC_PREDICTION=true ./scripts/start_navigation.sh "$PWD/maps/my_room.yaml"
```

课程源码包在 `maps/` 里另附四版实验地图，最后一次实车复测使用 `test_room_v4.yaml`。若场地已经变化，先为当前场地重新建图。地图去噪在临时副本上进行，原图保留。

启动时保持小车静止。检查 RViz 中的点云与地图是否重合，必要时用 **2D Pose Estimate** 指定位置，再用 **Nav2 Goal** 设置目标。预测模式中，橙线表示障碍物的预测位移，绿线表示规划路径。判断是否需要改道时还要比较双方到达相交区域的时间。

## 功能包与代码入口

| 目录 | 主要内容 |
| --- | --- |
| [yahboomcar_bringup](src/yahboomcar_bringup) | IMU 滤波、轮速与角速度融合、相机舵机及按键遥控 |
| [yahboomcar_description](src/yahboomcar_description) | 车体 URDF、网格模型与坐标变换 |
| [yahboomcar_nav](src/yahboomcar_nav) | 建图与导航启动文件、雷达过滤、初始定位、距离场匹配、运动目标跟踪及近场停车 |
| [yahboom_path_controller](src/yahboom_path_controller) | 双向循迹控制器、横穿避障规划插件和绕行幅度检查 |

导航启动文件沿用了 `navigation_dwb_launch.py` 和 `dwb_nav_params.yaml` 的文件名。实际控制插件为 `HeadingController`，普通模式使用 NavFn，预测模式使用 `CrossingPlanner`。定位和运动预测的主要代码在 [yahboomcar_nav/yahboomcar_nav](src/yahboomcar_nav/yahboomcar_nav) 中。雷达缺少逐束时间时，默认不假定扫描周期。

## 离线检查

编译完成后在仓库根目录执行。以下检查无需连接实车。

```bash
source scripts/common.sh
python3 -m pytest -q src/yahboomcar_nav/test
g++ -std=c++17 src/yahboom_path_controller/test/detour.cpp -o build/test_detour
./build/test_detour
```

## 实验记录

- [ROS 小车实验报告](ROS小车实验报告.md) 和 [实验记录](ROS小车实验记录.md) 说明各阶段的改动和复测结果。课程报告中的代码行号对应提交 `2448bb7`，补充中文注释后行号会有变化。
- 运行导航时，可在另一终端执行 `./scripts/record_navigation.sh trial "$PWD/maps/my_room.yaml"`，用 Ctrl+C 结束录制。数据保存在 `bags/`。
- [原厂导航快速入门](BASELINE_QUICKSTART.md) 和 [原厂导航命令](BASELINE_NAVIGATION_COMMANDS.md) 用于对照早期实验。原厂方案对应提交 `c6c491c`。
