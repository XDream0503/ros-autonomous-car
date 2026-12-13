# ros-autonomous-car

ROS 2 飞机巡检车：建图 → 定位导航 → 自动巡检 → 缺陷复查。

工作空间包含底盘驱动、速度安全层、SLAM、Nav2 配置、视觉检测、任务状态机、
Gazebo 仿真世界，以及与仿真世界对应的参考地图。

- ROS 2 Jazzy（Humble 也可，改 `ROS_DISTRO` 即可）
- 仿真零硬件依赖，`ros2 launch` 三行命令就能跑完整流程
- 真车通过串口协议接入，协议见 [真车接入](#真车接入)

---

## 设计约束

巡检车沿机身走一圈，相机看到疑似缺陷（锈斑、裂纹）时需要开回去再确认一次。
这条链路对几个环节有硬要求：

| 需求 | 实现 |
| --- | --- |
| 视觉连续多帧报同一处缺陷时状态保持稳定 | 缺陷按位置去重后进队列 |
| 视觉不回报完成时任务不能挂死 | 复查有超时，到点放弃并回到巡检 |
| 复查后不重复巡检已走过的航段 | 从被中断的航点继续 |
| 导航失败不能无限重试 | 单点重试有上限，超限进 FAULT 等人工复位 |
| 规划器输出异常速度时底盘不能照单执行 | 中间夹一层限幅 + 加速度约束 + 超时降速 |
| 指令中断时车必须停 | 250 ms 无新指令即斜坡停车 |

---

## 架构

```
                    ┌──────────────┐
   /camera/image_raw│ vision_node  │──/defects──┐
                    └──────────────┘            │
                                                ▼
   ┌────────────┐   navigate_to_pose   ┌────────────────┐
   │   Nav2     │◄─────────────────────│  mission_node  │
   │ controller │                      │  状态机 + 队列  │
   └─────┬──────┘                      └────────────────┘
         │ /cmd_vel
         ▼
   ┌────────────┐   /cmd_vel_safe   ┌──────────────────┐
   │ guard_node │──────────────────►│ Gazebo 差速插件  │
   │ 限幅/加速度 │                   │ 或 base_node 串口 │
   └────────────┘                   └──────────────────┘
```

`guard_node` 位于导航栈与底盘之间：Gazebo 差速插件和串口底盘都只订阅
`/cmd_vel_safe`，安全层因此在链路上不可绕过。

### 包划分

| 包 | 类型 | 职责 |
| --- | --- | --- |
| `inspection_msgs` | ament_cmake | `Defect`、`MissionStatus`、`StartMission` 接口 |
| `inspection_core` | ament_python | 任务状态机、速度安全层、任务/安全层/底盘桥三个节点 |
| `inspection_vision` | ament_python | OpenCV 缺陷检测，输出地图坐标系下的缺陷位置 |
| `inspection_bringup` | ament_cmake | 全部 launch、Nav2/SLAM 参数、URDF、Gazebo 世界、参考地图 |

`mission.py` 与 `guard.py` 不 import rclpy，可以脱离 ROS 直接跑单元测试：

```bash
cd src/inspection_core && python3 -m unittest discover -s test -v
```

30 个测试覆盖状态迁移、缺陷去重、复查超时、导航重试、限幅、斜坡减速、dt 钳位等。

---

## 安装

```bash
# 依赖（Ubuntu 24.04 + Jazzy）
sudo apt install ros-jazzy-desktop ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
                 ros-jazzy-slam-toolbox ros-jazzy-ros-gz ros-jazzy-teleop-twist-keyboard \
                 python3-colcon-common-extensions python3-rosdep
```

```bash
git clone https://github.com/XDream0503/ros-autonomous-car.git
cd ros-autonomous-car
./build.sh
source install/setup.bash
```

---

## 三步跑完

### 第一步：建图

```bash
./scripts/run_mapping.sh
```

另开终端遥控跑一圈：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

RViz 里看着 `/map` 长出来。跑完存图：

```bash
./scripts/save_map.sh              # 存到 ~/maps/hangar
```

### 第二步：定位导航

```bash
ros2 launch inspection_bringup navigation.launch.py map:=$HOME/maps/hangar.yaml
```

在 RViz 里用 `2D Goal Pose` 点一个点，车应该规划并走过去。这一步能走通，说明
地图、AMCL、代价地图、控制器、安全层全部就位。

> 包内附带一张 `maps/hangar.yaml` 参考地图，对应仿真世界，不建图也能直接验证导航。
> 换成自己的地图用 `map:=` 参数。

### 第三步：跑巡检

```bash
./scripts/run_mission.sh map:=$HOME/maps/hangar.yaml
```

另一个终端启动任务：

```bash
ros2 service call /inspection/start inspection_msgs/srv/StartMission "{start: true}"
```

观察：

```bash
ros2 topic echo /inspection/status     # 任务状态
ros2 topic echo /defects               # 缺陷上报
ros2 topic echo /guard/status          # 安全层输出
```

停车与复位：

```bash
ros2 service call /inspection/stop  inspection_msgs/srv/StartMission "{start: false}"
ros2 service call /inspection/reset inspection_msgs/srv/StartMission "{start: false}"
```

> `reset` 只能从 FAULT 退出，`stop` 不解除故障。故障需要显式复位。

---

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
| `/cmd_vel_safe` | `geometry_msgs/Twist` | 安全层输出，底盘唯一输入 |
| `/inspection/status` | `inspection_msgs/MissionStatus` | 任务状态，5 Hz |
| `/inspection/state` | `std_msgs/String` | 同上，JSON，便于 `echo` |
| `/guard/status` | `std_msgs/String` | 安全层当前输出与超时标志 |
| `/vision/debug_image` | `sensor_msgs/Image` | 带框的调试图 |

### 服务

| 服务 | 类型 | 作用 |
| --- | --- | --- |
| `/inspection/start` | `inspection_msgs/StartMission` | 启动巡检 |
| `/inspection/stop` | `inspection_msgs/StartMission` | 停止巡检 |
| `/inspection/reset` | `inspection_msgs/StartMission` | 故障复位 |
| `/guard/reset` | `std_srvs/Trigger` | 清空安全层状态 |

---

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

关键参数在 `config/mission.yaml`：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `waypoints` | 7 个点 | 巡检路线，扁平数组 `[x,y,yaw,...]` |
| `dock` | `[]` | 回充点，留空则巡检完停在原地 |
| `dedup_radius` | 0.6 | 小于该距离视为同一缺陷 |
| `min_confidence` | 0.5 | 低于此置信度丢弃 |
| `revisit_dwell` | 4.0 | 到达缺陷点后观察多久 |
| `revisit_timeout` | 90.0 | 单次复查总超时 |
| `goal_retries` | 2 | 单点导航失败重试次数 |
| `interrupt_on_defect` | true | 收到缺陷是否立即中断当前导航 |

换场地只需改建图和这张航点表，不用改代码。

---

## 速度安全层

`guard.py` 对每条指令做三件事：

1. **联合限幅**。按 `max(|v|/vmax, |w|/wmax)` 同比例缩放线速度与角速度，保持
   `(v, w)` 比例，使规划出的弧线可以复现。
2. **加速度约束**。平移与偏航分别受 `max_linear_accel` / `max_angular_accel`
   限制，起步和停车都是斜坡，减速度不超过该上限。
3. **超时降速**。250 ms 没有新指令时把**目标**设为 0，由加速度斜坡减到停。
   0.3 m/s 的车在 0.5 m/s² 约束下约 0.6 s 停稳，车轮不会打滑。

`max_dt` 把单步积分钳在 0.1 s，系统挂起后恢复不会一次性放出速度跳变。

参数在 `config/guard.yaml`。`max_linear` 需与 `nav2_params.yaml` 的 `max_vel_x`
保持一致：安全层负责兜底，常规限速由 Nav2 的控制器参数给出。

---

## 视觉检测

`config/vision.yaml` 里 `detector_type` 可选：

- `hsv_blob`：颜色阈值 + 形态学 + 轮廓筛选，找块状锈斑
- `edge_crack`：Canny + 闭运算 + 长宽比筛选，找细长裂纹

两者都只依赖 OpenCV，不下载模型权重。要接自己的模型，实现一个返回 `Detection`
列表的类，在 `detector.py:make_detector` 里注册即可。

**定位精度说明**：采用单目地面投影，假设缺陷落在车前 `ground_distance` 处的地面上，
用包围盒中心的横向偏移换算横向距离。这个精度足以把车开回去复看，不足以做精确测绘。
需要精确坐标时换成深度相机，并把 `ground_distance` 改为由测距给出。

---

## 真车接入

仿真不需要这一步。接真车时：

```bash
ros2 launch inspection_bringup hardware.launch.py port:=/dev/ttyUSB0
ros2 launch inspection_bringup mission.launch.py sim:=false use_sim_time:=false
```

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

**下位机必须自己实现一份超时停车**，不能只依赖上位机的看门狗。上位机崩溃时
车必须停，这是硬要求。

轮距、轮径、每圈计数在 `hardware.launch.py` 的参数里改。

---

## 常见问题

**Gazebo 起不来 / 话题对不上**

```bash
gz topic -l | grep -E 'scan|cmd_vel|odom'
```

差速插件的 `cmd_vel` 话题在 URDF 里写死为 `/cmd_vel_safe`。若 `gz topic -l` 显示的
名字带 `/model/inspection_car/` 前缀，改 `urdf/inspection_car.urdf.xacro` 里的
`<topic>` 与 `sim.launch.py` 里的 `BRIDGE_TOPICS`，两边保持一致。

**Nav2 一直处于 inactive**

```bash
ros2 lifecycle get /controller_server
```

多半是参数文件某个插件名写错。看 `~/.ros/log/latest/` 下对应节点的日志。

**车不动，但 `/cmd_vel` 有数据**

按顺序查：`/cmd_vel` → `/cmd_vel_safe` → 底盘。`ros2 topic echo /guard/status`
如果 `stale: true`，说明指令没进来或者超时了。

**AMCL 定位飘**

`nav2_params.yaml` 里 `initial_pose` 必须落在地图的空闲区域。默认是 `(1.0, 1.0)`，
对应参考地图左下角。换了自己的地图记得改。

**建图有重影**

机库里立柱多，把 `slam_toolbox.yaml` 的 `minimum_travel_distance` 调小、
`loop_search_maximum_distance` 调大，走慢一点，多绕两圈。

---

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
    ├── inspection_core/      状态机 + 安全层 + 底盘桥
    ├── inspection_vision/    视觉检测
    └── inspection_bringup/   launch / config / urdf / worlds / maps / rviz
```

---

## 许可

Apache-2.0
