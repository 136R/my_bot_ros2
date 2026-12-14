# my_bot

基于 ROS 2 Humble 的室内差速移动机器人软件栈，涵盖建图、定位、导航与任务调度。

https://github.com/user-attachments/assets/74621ad2-977a-49ee-969a-1792fb581266

- 计算平台：Orange Pi 5 Pro（RK3588）
- 底层控制：STM32F303，负责电机闭环与 IMU 采集，经 UART 与上位机通信
- 激光雷达：思岚 C1
- 应用场景：移动垃圾桶。用户在 APP 上选择目标点，机器人前往并等待，使用完毕后返回待命点

仿真（Gazebo Harmonic）与实机共用同一套代码，通过 `use_sim_time` 切换参数。

## 功能

- **建图与定位**：SLAM Toolbox，建图与定位分别配置参数，支持按地图名切换
- **导航**：Nav2，两种控制器可选
  - `rpp`：ThetaStar 全局规划 + Regulated Pure Pursuit 跟踪
  - `neupan_smac2d`：SmacPlanner2D 全局规划 + [NeuPAN](https://github.com/136R/neupan_cpp)（基于神经网络的 MPC，直接利用点云避障）
- **禁行区**：基于 Nav2 Keepout Filter，禁行区掩码更新后自动热加载
- **雷达运动去畸变**：按每束采样时刻插值位姿；车身倾斜（如越过门槛）时丢弃整帧，避免在地图中产生虚假障碍
- **任务层**：召唤 → 前往 → 等待 → 归位状态机，含导航卡死看门狗与电量监测
- **开机自启**：systemd 服务配合模式管理节点，支持在 APP 上切换建图 / 导航模式

## 架构（实机）

```
STM32F303 ←─UART─→ Stm32SerialHardware（ros2_control 插件）
                                   │
              ┌────────────────────┼────────────────────┐
              ▼                    ▼                     ▼
  DiffDriveController     IMUSensorBroadcaster   JointStateBroadcaster
   /diff_cont/odom         /imu_broad/imu          /joint_states
       │                        │
       └──────────┬─────────────┘
                  ▼
     EKF（robot_localization）→ /odometry/filtered + TF odom→base_footprint

思岚 C1 ─USB─→ sllidar_node → /scan → ScanDeskew → /scan_deskewed → LaserFilter → /scan_filtered

TwistMux：/cmd_vel_keyboard 优先于 /cmd_vel_nav → /diff_cont/cmd_vel_unstamped
```

## 包说明


| 包                          | 职责                                                                            |
| --------------------------- | ------------------------------------------------------------------------------- |
| `my_bot`                    | 机器人 URDF/Xacro + Gazebo 仿真世界与 launch                                    |
| `my_bot_hw`                 | 实机部分：ros2_control 硬件插件（与 STM32 串口通信）、雷达去畸变、bringup、开机自启 |
| `my_bot_slam`               | SLAM Toolbox 的 launch、参数，以及一张示例仿真地图                              |
| `my_bot_nav`                | Nav2 的 launch 与参数、keepout 禁行区流水线、自定义规划器插件                   |
| `my_bot_task`               | 任务层状态机、导航卡死看门狗、电量监测                                          |
| `sllidar_ros2`              | 思岚雷达驱动（厂商代码，含本地修改，BSD 许可证）                                |
| `neupan_cpp`（子模块）      | NeuPAN 的 C++ 实现与 Nav2 控制器插件（GPL-3.0）                                 |
| `gz_ros2_control`（子模块） | 上游 gz_ros2_control，用于 Humble + Gazebo Harmonic 源码编译                    |

## 环境与编译

- Ubuntu 22.04 + ROS 2 Humble
- Gazebo Harmonic（`ros-humble-ros-gzharmonic`）
- NeuPAN 需要 osqp 与 osqp-eigen，安装方法见 [neupan_cpp 的 README](https://github.com/136R/neupan_cpp)

```bash
git clone --recursive <本仓库地址> ~/my_bot_ws
cd ~/my_bot_ws
rosdep install --from-paths src --ignore-src -r -y
export GZ_VERSION=harmonic
colcon build --symlink-install --packages-skip-regex '.*_demos|.*_tests|ign_ros2_control' \
  --cmake-args -DCMAKE_POSITION_INDEPENDENT_CODE=ON   # 必需：neupan 静态库需链接进插件
source install/setup.bash
```

## 仿真快速开始

地图统一存放于 `~/.maps/<地图名>/`。首先复制示例地图：

```bash
mkdir -p ~/.maps && cp -r src/my_bot_slam/maps/my_world_40 ~/.maps/
```

随后在三个终端中依次启动（每个终端需先执行 `source install/setup.bash`）：

```bash
# 1. Gazebo（默认世界 my_world_40.sdf，无界面）
ros2 launch my_bot launch_sim.launch.py

# 2. 定位
ros2 launch my_bot_slam slam.launch.py use_sim_time:=true mode:=localization map:=my_world_40

# 3. 导航（controller 可选 rpp / neupan_smac2d）
ros2 launch my_bot_nav nav.launch.py use_sim_time:=true controller:=neupan_smac2d map:=my_world_40
```

通过 RViz 的「2D Goal Pose」下发导航目标：

```bash
rviz2 -d $(ros2 pkg prefix my_bot)/share/my_bot/config/rviz/my_bot.rviz
```

运行完整任务闭环时，将第 3 步替换为：

```bash
ros2 launch my_bot_task task.launch.py use_sim_time:=true map:=my_world_40
```

### 建图

```bash
ros2 launch my_bot_slam slam.launch.py use_sim_time:=true mode:=mapping
```

`my_bot_slam/scripts/save_map.sh` 依赖配套 APP 后端生成栅格地图。未部署 APP 时可手动保存：

```bash
mkdir -p ~/.maps/<名字>
ros2 run nav2_map_server map_saver_cli -f ~/.maps/<名字>/<名字>
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '$HOME/.maps/<名字>/<名字>'}"
```

## 实机

- 底盘固件不包含在本仓库中，串口协议（帧头与字段布局）见 `my_bot_hw/src/stm32_serial_hw.cpp`
- 底盘启动：`ros2 launch my_bot_hw robot_bringup.launch.py serial_port:=<STM32 串口> lidar_port:=<雷达串口>`
- 开机自启：`my_bot_hw/autostart/robot.service`，安装前需将其中的用户名与路径替换为实际值；雷达端口可通过环境变量 `LIDAR_PORT` 覆盖

## Web 端 / APP（可选）

配套上位机见 [136R/ROS_Flutter_Gui_App](https://github.com/136R/ROS_Flutter_Gui_App)，
基于 [chengyangkj/ROS_Flutter_Gui_App](https://github.com/chengyangkj/ROS_Flutter_Gui_App) 修改，
新增任务召唤卡片、APP 上建图与模式切换、三步重定位等功能，并适配本项目的禁行区流水线。
后端默认部署在 `~/ros_flutter_gui`，启动后浏览器访问 `http://<机器人IP>:8080`；构建与部署方法见该仓库 README。

未部署时可通过 RViz 的「2D Goal Pose」下发目标，其余功能不受影响。

## 许可证

本仓库自有代码采用 [Apache-2.0](LICENSE)。第三方部分保留各自许可证：
`sllidar_ros2`（BSD）、`neupan_cpp`（GPL-3.0，以子模块引用）、`gz_ros2_control`（Apache-2.0，以子模块引用）。
