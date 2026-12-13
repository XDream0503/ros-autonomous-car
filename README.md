# 基于 ROS 2 的飞机外观巡检雷达车

飞机外观巡检中，地面雷达车沿机身周围的航点行驶。激光雷达提供二维扫描数据，车端利用这些数据建立机库地图并确定车辆位置。Nav2 根据地图和航点规划路线，相机沿途采集机身图像，OpenCV 标出疑似锈斑或裂纹。

本项目负责地面雷达车的建图、定位导航、运动控制和图像处理。第一次使用可以先加载仓库自带的机库地图，在 Gazebo 中观察车辆如何按航点巡检。接入实车时，沿用同一套任务和视觉节点。

![雷达车巡检流程](docs/architecture.svg)

## 1. 安装与编译

以下命令使用 Ubuntu 24.04 和 ROS 2 Jazzy。配置好 ROS 2 软件源后，在终端执行以下命令。

```bash
sudo apt update
sudo apt install ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox ros-jazzy-ros-gz ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-cv-bridge ros-jazzy-xacro python3-serial python3-opencv \
  python3-colcon-common-extensions python3-rosdep
source /opt/ros/jazzy/setup.bash
git clone https://github.com/XDream0503/ros-autonomous-car.git
cd ros-autonomous-car
```

首次使用 rosdep 时执行一次 `sudo rosdep init`。然后在仓库根目录编译并加载工作空间。

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 pkg prefix inspection_bringup
```

最后一条命令会显示启动包的安装路径。后续每个新终端都从仓库根目录开始，先执行以下两行。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

## 2. 用机库地图跑一次巡检

### 终端一 · 加载车辆和地图

```bash
ros2 launch inspection_bringup mission.launch.py
```

这个启动文件会加载 Gazebo、导航、图像检测和任务节点。默认出生点和定位初值均为 (1.0 m, 1.0 m)。在 RViz 中查看车辆位置，确认激光扫描点与地图里的墙面重合。

### 终端二 · 启动巡检

```bash
ros2 lifecycle get /controller_server
ros2 action info /navigate_to_pose
```

等控制器进入 `active`，并在终端一看到 `navigate_to_pose 动作服务已就绪`，再发送启动请求。

```bash
ros2 service call /inspection/start inspection_msgs/srv/StartMission "{start: true}"
ros2 topic echo /inspection/state
```

观察 JSON 中的 `state` 和 `waypoint`。启动后状态从 `IDLE` 进入 `INSPECT`，车辆按顺序访问七个航点。默认路线从 (1, 1) 开始，第二个目标是 (4, 1)。到达终点后状态变为 `DONE`。

### 终端三 · 观察传感器和车速

每次运行一条命令。按 Ctrl+C 结束当前观察，再执行下一条。

```bash
ros2 topic hz /scan
ros2 topic hz /camera/image_raw
ros2 topic echo /guard/status
ros2 topic echo /defects
```

在 RViz 中添加 Image 显示项，选择 `/vision/debug_image` 查看检测框。发现疑似缺陷时，`pending` 表示待查看的位置数，`revisited` 表示已完成复查的位置数。任务节点按位置合并重复检测，车辆到达目标点后默认停留 4 秒，再继续原来的巡检路线。

## 3. 在仿真中建图和更换路线

结束上面的仿真后，在终端一启动建图模式。启动后，按下面的步骤操作。

```bash
bash scripts/run_mapping.sh
```

在终端二启动键盘控制，沿通道缓慢行驶一圈。在 RViz 观察激光点和地图边界，经过入口、转角和机身两侧时留出足够的扫描视野。

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

地图轮廓闭合后，在终端三保存地图。

```bash
bash scripts/save_map.sh
```

保存结果为 `~/maps/hangar.yaml` 和对应栅格图。结束建图进程，再选一种方式启动。

| 用途 | 命令 |
| --- | --- |
| 在 RViz 中用 2D Goal Pose 指定一个目标点 | `ros2 launch inspection_bringup navigation.launch.py map:=$HOME/maps/hangar.yaml` |
| 跑整条巡检路线 | `bash scripts/run_mission.sh map:=$HOME/maps/hangar.yaml` |

### 设置巡检路线

在 [mission.yaml](src/inspection_bringup/config/mission.yaml) 中，每三个数表示一个航点，依次为 x 坐标、y 坐标和车头朝向。坐标单位是米，朝向单位是弧度。下面的路线让雷达车向前走 3 米，再向左转向下一段。

```yaml
mission_node:
  ros__parameters:
    waypoints: [1.0, 1.0, 0.0, 4.0, 1.0, 1.57, 4.0, 4.0, 1.57]
```

只替换 `waypoints` 字段，保留其他参数。用新地图时，同时在 [nav2_params.yaml](src/inspection_bringup/config/nav2_params.yaml) 里把 `initial_pose` 设为实际出发位置。重新加载任务后，观察车辆能否依次到达各点。

## 4. 调整图像检测

在 [vision.yaml](src/inspection_bringup/config/vision.yaml) 中设置 `detector_type`，重启视觉节点后观察同一画面的检测框。

- **锈斑检测**　选择 `hsv_blob`。先调 `hsv_lower` 和 `hsv_upper` 圈出目标颜色，再用 `min_area_ratio` 和 `max_area_ratio` 过滤过小或过大的区域。
- **裂纹检测**　选择 `edge_crack`，将 `label` 改为 `crack`。程序通过边缘检测和形态学闭运算连接断开的边缘，再根据轮廓形状筛选细长区域。

[detector.py](src/inspection_vision/inspection_vision/detector.py) 输出归一化包围框和置信度。[vision_node.py](src/inspection_vision/inspection_vision/vision_node.py) 结合车辆位姿、水平视场角和预设前向距离估算目标在地图中的位置。默认距离为 0.8 m，水平视场角为 1.22 rad。接入自己的相机时，先用画面左、中、右三个已知标记核对地图坐标和方向。以车头为 x 正向时，图像右侧的目标应落在车体 y 负向。

## 5. 接入地面雷达车

启动激光雷达和相机驱动，分别将扫描数据和图像发布到 `/scan`、`/camera/image_raw`。在 [车辆模型](src/inspection_bringup/urdf/inspection_car.urdf.xacro) 中设置雷达、相机相对车体的安装位姿。用 `ros2 topic hz` 查看两个话题的频率。

终端一运行底盘桥。将串口设备名、轮距、轮半径和车轮每转有效计数换成实车参数。以下数值为启动文件默认值。

```bash
ros2 launch inspection_bringup hardware.launch.py port:=/dev/ttyUSB0 \
  baud:=115200 wheel_separation:=0.36 wheel_radius:=0.075 ticks_per_rev:=1024.0
```

终端二加载现场地图并使用系统时间。

```bash
ros2 launch inspection_bringup mission.launch.py sim:=false use_sim_time:=false map:=$HOME/maps/hangar.yaml
```

先在静止状态检查 `/odom`，再架空驱动轮核对编码器方向、零速响应和通信中断停车。确认定位与车头朝向一致后，在空旷区域低速验证单个目标点。

### 串口协议

ASCII 行协议，115200 8N1，`\n` 结尾。

上位机 → 下位机：

```
V <linear_mm_s> <angular_mrad_s>\n
```

例：`V 250 -300` 表示前进 0.25 m/s、顺时针转 0.3 rad/s。

下位机 → 上位机：

```
E <left_ticks> <right_ticks>\n     # 本周期增量编码器计数
B <percent>\n                      # 可选，电量
```

下位机记录最后一帧有效速度指令的接收时刻。超过约定时间仍未收到新帧时，独立将驱动输出置零。上位机串口收发与里程计积分见 [base_node.py](src/inspection_core/inspection_core/base_node.py)。

## 6. 对照源码理解任务执行

### 包划分

| 包 | 类型 | 职责 |
| --- | --- | --- |
| `inspection_msgs` | ament_cmake | `Defect`、`MissionStatus`、`StartMission` 接口 |
| `inspection_core` | ament_python | 任务状态机、速度控制层、任务/速度控制/底盘桥三个节点 |
| `inspection_vision` | ament_python | OpenCV 缺陷检测，输出地图坐标系下的缺陷位置 |
| `inspection_bringup` | ament_cmake | 全部 launch、Nav2/SLAM 参数、URDF、Gazebo 世界、参考地图 |

[mission.py](src/inspection_core/inspection_core/mission.py) 决定下一步动作，[mission_node.py](src/inspection_core/inspection_core/mission_node.py) 把航点交给 Nav2。[guard.py](src/inspection_core/inspection_core/guard.py) 对导航指令限速并约束加速度，底盘订阅处理后的 `/cmd_vel_safe`。

在仓库根目录运行以下命令，可以逐项查看状态切换、缺陷去重和速度控制的测试结果。

```bash
python3 -m unittest discover -s src/inspection_core/test -v
```

## 任务状态机

```
        start               到达/失败处理完
IDLE ─────────► INSPECT ◄─────────────────┐
  ▲               │  │                    │
  │        收到缺陷│  │走完所有航点          │
  │               ▼  ▼                    │
  │            REVISIT ──复查完成/超时──────┘
  │               │
  │           连续导航失败
  │               ▼
  └──reset──── FAULT

  走完所有航点且配置了 dock ──► RETURN ──► DONE
```

关键参数在 [mission.yaml](src/inspection_bringup/config/mission.yaml)：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `waypoints` | 7 个点 | 巡检路线，扁平数组 `[x,y,yaw,...]` |
| `dock` | `[]` | 回充点，留空则巡检完停在原地 |
| `dedup_radius` | 0.6 | 距离不超过该值时合并，单位 m |
| `min_confidence` | 0.5 | 低于此置信度丢弃 |
| `revisit_dwell` | 4.0 | 到达后停留时间，单位 s |
| `revisit_timeout` | 90.0 | 单次复查时限，单位 s |
| `goal_retries` | 2 | 单点导航失败重试次数 |
| `interrupt_on_defect` | true | 收到缺陷是否立即中断当前导航 |

## 速度控制层

`guard.py` 对每条指令做三件事：

1. **联合限幅**。按 `max(|v|/vmax, |w|/wmax)` 同比例缩放线速度与角速度，保持
   `(v, w)` 比例，使规划出的弧线可以复现。
2. **加速度约束**。平移与偏航分别受 `max_linear_accel` / `max_angular_accel`
   限制，起步和停车都是斜坡，减速度不超过该上限。
3. **超时降速**。250 ms 没有新指令时把**目标**设为 0，由加速度斜坡减到停。
   0.3 m/s 的车在 0.5 m/s² 约束下约 0.6 s 停稳，车轮不会打滑。

`max_dt` 把单步积分钳在 0.1 s，系统挂起后恢复不会一次性放出速度跳变。

参数在 [guard.yaml](src/inspection_bringup/config/guard.yaml)。`max_linear` 需与 `nav2_params.yaml` 的 `max_vel_x` 保持一致。

## 话题与服务

### 订阅

| 话题 | 类型 | 谁发 |
| --- | --- | --- |
| `/scan` | `sensor_msgs/LaserScan` | 雷达 |
| `/camera/image_raw` | `sensor_msgs/Image` | 相机 |
| `/odom` | `nav_msgs/Odometry` | 底盘 |
| `/cmd_vel` | `geometry_msgs/Twist` | Nav2 |
| `/defects` | `inspection_msgs/Defect` | vision_node |

### 发布

| 话题 | 类型 | 说明 |
| --- | --- | --- |
| `/cmd_vel_safe` | `geometry_msgs/Twist` | 限幅后的速度，底盘唯一输入 |
| `/inspection/status` | `inspection_msgs/MissionStatus` | 任务状态，5 Hz |
| `/inspection/state` | `std_msgs/String` | 同上，JSON，便于 `echo` |
| `/guard/status` | `std_msgs/String` | 速度控制层当前输出与超时标志 |
| `/vision/debug_image` | `sensor_msgs/Image` | 带框的调试图 |

### 服务

| 服务 | 类型 | 作用 |
| --- | --- | --- |
| `/inspection/start` | `inspection_msgs/StartMission` | 启动巡检 |
| `/inspection/stop` | `inspection_msgs/StartMission` | 停止巡检 |
| `/inspection/reset` | `inspection_msgs/StartMission` | 故障复位 |
| `/guard/reset` | `std_srvs/Trigger` | 清空速度控制层状态 |

## 观察导航和底盘输出

**核对 Gazebo 话题**

```bash
gz topic -l | grep -E 'scan|cmd_vel|odom'
```

差速插件的 `cmd_vel` 话题在 URDF 里配置为 `/cmd_vel_safe`。若 `gz topic -l` 显示的
名字带 `/model/inspection_car/` 前缀，改 `urdf/inspection_car.urdf.xacro` 里的
`<topic>` 与 `sim.launch.py` 里的 `BRIDGE_TOPICS`，两边保持一致。

**查看 Nav2 控制器状态**

```bash
ros2 lifecycle get /controller_server
```

控制器进入 active 后，在 RViz 中核对初始位姿和地图。如果车辆静止，依次查看 `/cmd_vel`、`/cmd_vel_safe` 和 `/odom`，分别确认导航指令、限幅后指令与底盘反馈。

## 目录结构

```
ros-autonomous-car/
├── build.sh
├── scripts/
│   ├── run_mapping.sh        建图
│   ├── save_map.sh           存图
│   ├── run_navigation.sh     只跑导航
│   ├── run_mission.sh        跑完整巡检
│   └── make_default_map.py   生成参考地图
└── src/
    ├── inspection_msgs/      接口
    ├── inspection_core/      状态机 + 速度控制层 + 底盘桥
    ├── inspection_vision/    视觉检测
    └── inspection_bringup/   launch / config / urdf / worlds / maps / rviz
```

---

## 许可

Apache-2.0
