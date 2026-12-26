# yahboom-nav

Yahboom 四轮差速小车的 ROS 2 建图与自主导航程序。普通导航使用三帧激光扫描完成初始定位，行驶中用双分辨率距离场匹配点云。控制器根据前视点选择前进或倒车，用 PID 调整车身朝向。动态预测是单独的启动选项，默认关闭。

## 解压后怎么运行

**这是完整的 ROS 2 源码工作空间。** 在已经装好下列依赖的 Yahboom 虚拟机中，解压后在新目录编译一次即可运行，无需另建工作空间或手动复制功能包。后续从同一个目录启动时可以跳过编译。源码包不含虚拟机、ROS 2 和厂家的外部工作空间。

### 1. 解压、检查和编译

在 Ubuntu 的 Bash 终端进入存放 `yahboom-nav.zip` 的目录，把压缩包解压到一个空目录。以下命令的目标位置是 `~/cps-pj/yahboom-nav`。从 Git 克隆的用户直接进入仓库，从 `chmod` 这行开始。

```bash
mkdir -p "$HOME/cps-pj"
unzip yahboom-nav.zip -d "$HOME/cps-pj"
cd "$HOME/cps-pj/yahboom-nav"
chmod +x scripts/*.sh
./scripts/check_env.sh
./scripts/build.sh
source scripts/common.sh
```

检查脚本仅在本机读取依赖和配置。若有缺项，按下方的[环境与依赖](#环境与依赖)补齐后再编译。编译结束时应显示 `4 packages finished`。另开终端时先进入解压后的仓库根目录。

### 2. 不接小车也能验证代码

```bash
source scripts/common.sh
python3 -m pytest -q src/yahboomcar_nav/test
g++ -std=c++17 src/yahboom_path_controller/test/detour.cpp -o build/test_detour
./build/test_detour
```

本次复测通过 34 项 Python 测试。C++ 测试检查候选路线的额外路程和偏移量，正常结束时无输出。离线测试不发送小车运动指令。

### 3. 接入小车

```bash
./scripts/check_env.sh --robot
```

此命令检查本机的实车依赖、IMU 启动文件和 EKF 输入配置。它不会启动容器或连接底盘。实车还需要图形桌面、可用的 Docker 服务和 sudo 权限。确认 ESP32 设置的 Agent 地址是虚拟机当前的 IP，UDP 端口为 8090，双方使用相同的 ROS 域号（本项目默认 20）。启动脚本会启动或复用 micro-ROS Agent 并等待 `/scan`，还需确认 `/imu` 和 `/odom_raw` 正常更新。

课程压缩包内含四套实验地图，Git 仓库不含实测地图。在原复测场地可以跳过建图，执行 `./scripts/start_navigation.sh "$PWD/maps/test_room_v4.yaml"`。换场地或使用 Git 版时，先按下方步骤建图，或提供与当前场地相符的地图及其 PGM 文件。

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

使用已有地图时，将命令中的 `my_room.yaml` 换成对应的地图文件名。导航启动时在临时副本上去噪，原始地图保留。

启动时保持小车静止。检查 RViz 中的点云与地图是否重合，必要时用 **2D Pose Estimate** 指定位置，再用 **Nav2 Goal** 设置目标。预测模式中，橙线表示障碍物的预测位移，绿线表示规划路径。判断是否需要改道时还要比较双方到达相交区域的时间。

## 环境与依赖

实测环境为 Ubuntu 22.04.3、Python 3.10.12、ROS 2 Humble 和 Nav2 1.1.12。使用 ROS 对应的系统 Python。厂家虚拟机已经具备这些依赖时，直接运行检查脚本即可。

- **Python** 依赖列在 [requirements.txt](requirements.txt)。缺少相应库时，在仓库根目录运行 `python3 -m pip install --user -r requirements.txt`。该文件只安装 Python 库，Tk、ROS 2 和硬件驱动需要另外准备。
- **Ubuntu 和 ROS 2**。下方命令适用于已配置 ROS 2 Humble 软件源并安装 Humble 桌面版的 Ubuntu 22.04。根据实际缺项选择安装。各功能包的 ROS 依赖还列在各自的 `package.xml` 中。
- **实车通信**。准备好 Docker、`microros/micro-ros-agent:humble` 镜像、`sudo` 和 `ss`。使用原厂虚拟机时保留下面三个外部工作空间。

```bash
sudo apt install unzip build-essential cmake python3-colcon-common-extensions \
  python3-pip python3-tk python3-yaml python3-pytest iproute2 \
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rviz2 \
  ros-humble-joint-state-publisher ros-humble-robot-state-publisher \
  ros-humble-xacro ros-humble-sensor-msgs-py ros-humble-tf2-ros-py \
  ros-humble-rosbag2 ros-humble-rosbag2-py
```

[环境脚本](scripts/common.sh) 先加载 `/opt/ros/humble/setup.bash`，然后依次加载下表各目录中的 `install/setup.bash`，最后加载本仓库的安装目录。若外部工作空间位置不同，在该脚本中调整路径。

| 原厂工作空间 | 用途和需要核对的配置 |
| --- | --- |
| `/home/yahboom/imu_ws` | `imu_complementary_filter` 的启动文件将输入 `/imu/data_raw` 重映射到小车的 `/imu`，滤波结果发布到 `/imu/data` |
| `/home/yahboom/gmapping_ws` | 提供 `slam_gmapping` 和 `openslam_gmapping`，用于激光建图 |
| `/home/yahboom/yahboomcar_ws` | 提供 `robot_localization`，其 `params/ekf.yaml` 中 `odom0` 为 `/odom_raw`，`imu0` 为 `/imu/data` |

自行搭建环境时也可以提供等效的 ROS 包和配置。仅安装同名包时，请核对 IMU 的重映射和 EKF 的输入话题。

## 功能包与代码入口

| 目录 | 主要内容 |
| --- | --- |
| [yahboomcar_bringup](src/yahboomcar_bringup) | IMU 滤波、轮速与角速度融合、相机舵机及按键遥控 |
| [yahboomcar_description](src/yahboomcar_description) | 车体 URDF、网格模型与坐标变换 |
| [yahboomcar_nav](src/yahboomcar_nav) | 建图与导航启动文件、雷达过滤、初始定位、距离场匹配、运动目标跟踪及近场停车 |
| [yahboom_path_controller](src/yahboom_path_controller) | 双向循迹控制器、横穿避障规划插件和绕行幅度检查 |

导航启动文件沿用了 `navigation_dwb_launch.py` 和 `dwb_nav_params.yaml` 的文件名。实际控制插件为 `HeadingController`，普通模式使用 NavFn，预测模式使用 `CrossingPlanner`。定位和运动预测的主要代码在 [yahboomcar_nav/yahboomcar_nav](src/yahboomcar_nav/yahboomcar_nav) 中。雷达缺少逐束时间时，默认不假定扫描周期。

## 实验记录

- [ROS 小车实验报告](ROS小车实验报告.md) 和 [实验记录](ROS小车实验记录.md) 说明各阶段的改动和复测结果。课程报告中的代码行号对应提交 `2448bb7`，补充中文注释后行号会有变化。
- 运行导航时，可在另一终端执行 `./scripts/record_navigation.sh trial "$PWD/maps/my_room.yaml"`，用 Ctrl+C 结束录制。数据保存在 `bags/`。
- [原厂导航快速入门](BASELINE_QUICKSTART.md) 和 [原厂导航命令](BASELINE_NAVIGATION_COMMANDS.md) 用于对照早期实验。原厂方案对应提交 `c6c491c`。
