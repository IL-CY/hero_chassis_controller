# hero_chassis_controller

RoboMaster 英雄机器人底盘控制器（DynamicX 梯队队员考核 · 选做部分）。

以 [rm_template](https://github.com/gdut-dynamic-x/rm_template) 为模板创建的 ros_control 控制器插件。

**Keywords:** RoboMaster, ROS, ros_control, PID, mecanum, odometry, tf2, chassis controller

### License

The source code is released under a [BSD 3-Clause license](LICENSE).

**Author: chancy-lee<br />
Affiliation: [DynamicX](https://github.com/gdut-dynamic-x)<br />
Maintainer: chancy-lee, lichengxi2@mails.gdut.edu.cn**

The hero_chassis_controller package has been tested under [ROS] Noetic on Ubuntu 20.04.

## Overview

继承 `controller_interface::Controller<hardware_interface::EffortJointInterface>` 的麦轮底盘控制器，
运行在 `gazebo_ros_control` 里，完整实现「速度指令 → 四轮力矩 → 里程计」的闭环：

```
/cmd_vel --> [世界系->车体系: tf2 查询] --> 逆运动学 --> 四轮期望转速
                                                          |
                                                四轮 PID（期望-实际）
                                                          |
                                                        力矩 --> Gazebo
                                                          |
                      正运动学 <-- 四轮实际转速 -----------+
                          |
                   积分 -> 位姿 -> /odom + tf(odom -> base_link)
```

### 完成的功能（对应考核项）

| 题号 | 功能 | 代码位置 |
|---|---|---|
| 选做 4 | 四轮各一个 `control_toolbox::Pid` 速度环，输出力矩限幅 ±5 N·m | `update()` |
| 选做 5 | 麦轮逆运动学（`k = 0.4`）、等比缩放限速、`/cmd_vel` 超时停车 | `update()` |
| 选做 6 | 正运动学（逆解矩阵转置）、位姿积分、发 `/odom` 与 `odom->base_link`（tf2） | `publishOdometry()` |
| 选做 7 | 世界坐标系速度控制：tf2 查询后按 `R(-yaw)` 转到车体系，`odom_mode` 开关 | `odom2Base()` |
| 选做 8 | `teleop_twist_keyboard` 键盘操控（零改动接入） | 见下文 |

## Installation

### Dependencies

- [Robot Operating System (ROS)](http://wiki.ros.org) Noetic
- `control_toolbox`, `controller_interface`, `hardware_interface`, `pluginlib`
- `geometry_msgs`, `nav_msgs`, `tf2`, `tf2_ros`
- 仿真环境：`rm_description_for_task`、`rm_gazebo`

### Building

```bash
cd catkin_workspace/src
git clone https://github.com/IL-CY/hero_chassis_controller.git
cd ../
catkin build hero_chassis_controller
source devel/setup.bash
```

## Usage

### 起仿真 + 控制器

```bash
roslaunch hero_chassis_controller hero_chassis_controller.launch
```

启动日志里出现下面两行表示成功：

```
Spawn status: SpawnModel: Successfully spawned entity
Controller Spawner: Loaded controllers: controller/hero_chassis_controller, controller/joint_state_controller
```

### 发速度指令

```bash
# 直行 0.3 m/s
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {x: 0.3}}'
# 左移 0.3 m/s（麦轮横移）
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{linear: {y: 0.3}}'
# 原地逆时针 0.6 rad/s
rostopic pub -r 10 /cmd_vel geometry_msgs/Twist '{angular: {z: 0.6}}'
```

松开 0.5 s 后自动停车（`cmd_vel_timeout`）。

### 键盘操控（选做 8）

```bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py
```

| 按键 | 动作 |
|---|---|
| `i` / `,` | 前进 / 后退 |
| `J` / `L` | 左移 / 右移（麦轮横移） |
| `j` / `l` | 原地左转 / 右转 |
| `u` / `o` / `m` / `.` | 斜向 |
| `k` | 停车（松开按键不会自动停，必须按 `k`） |
| `q` / `z` | 整体加减速 ±10% |
| `w` / `x` | 只调线速度 |

## Topics

| 话题 | 类型 | 方向 | 说明 |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | 订阅 | 速度指令，语义由 `odom_mode` 决定 |
| `/odom` | `nav_msgs/Odometry` | 发布 | 位姿（odom 系）+ 速度（base_link 系） |
| `/tf` | `tf2_msgs/TFMessage` | 发布 | `odom -> base_link` |
| `/joint_states` | `sensor_msgs/JointState` | 订阅 | 轮子实际转速、位置 |

## Config files

`config/controllers.yaml`：

| 参数 | 默认 | 说明 |
|---|---|---|
| `wheel_radius` | 0.07625 | 轮半径，m（来自 URDF） |
| `wheel_separation_x` | 0.4 | 前后轮距，m（URDF `wheel_track`） |
| `wheel_separation_y` | 0.4 | 左右轮距，m（URDF `wheel_base`） |
| `max_wheel_velocity` | 50.0 | 关节限速，rad/s（等比缩放） |
| `max_effort` | 5.0 | 力矩上限，N·m（PID 输出饱和） |
| `cmd_vel_timeout` | 0.5 | 指令超时停车，s；`<=0` 关闭 |
| `odom_mode` | false | `false` 底盘坐标系 / `true` 世界坐标系 |
| `pid_fl` `pid_fr` `pid_bl` `pid_br` | — | 四个轮子的 `p` / `i` / `d` / `i_clamp` |

### 两种速度模式

```yaml
# 底盘坐标系（第 5 题语义）：linear.x = 车头方向
odom_mode: false

# 世界坐标系（第 7 题语义）：linear.x = odom 的 +x，与车头朝向无关
odom_mode: true
```

参数在 `init()` 读取，**改完需重启控制器**（`roslaunch` 重启即可）。

## Dynamic reconfigure

PID 增益写在 `controllers.yaml` 的 `pid_fl` / `pid_fr` / `pid_bl` / `pid_br` 四组里，
`control_toolbox::Pid::init()` 会自动开启动态参数服务，运行时可直接用 rqt_reconfigure 调：

```bash
rosrun rqt_reconfigure rqt_reconfigure
rosrun rqt_plot rqt_plot     # 建议画 /joint_states/velocity[0]、/odom/pose/pose/position/x
```

## 实测数据（Gazebo 真值对比）

| 实验 | 指令 | 里程计 | Gazebo 真值 | 偏差 |
|---|---|---|---|---|
| 直行 | `linear.x = 0.3` x 3.3 s | 0.955 m | 0.946 m | 9 mm（约 1%） |
| 左移 | `linear.y = 0.3` x 1.7 s | 0.425 m | 0.424 m | 1 mm |
| 原地转一圈 | `angular.z = 0.6` x 10.5 s | 347° | 344° | 3° |
| 世界系 vs 底盘系 | 车头 90° + `linear.x = 0.3` | dx=0.58 / dx=0.03 | dy=0.00 / dy=0.58 | 方向差 90° |

## Directory structure

```
hero_chassis_controller/
├── CMakeLists.txt
├── package.xml
├── hero_chassis_controller_plugins.xml   # pluginlib 插件导出
├── config/controllers.yaml               # 控制器参数（几何/限幅/PID/模式）
├── launch/hero_chassis_controller.launch # 仿真 + 控制器
├── include/hero_chassis_controller/
│   └── hero_chassis_controller.h
└── src/
    └── hero_chassis_controller.cpp       # 逆解 / PID / 正解 / 里程计 / 世界系速度
```

## 开发分工与提交记录

本考核为**一人一组**，全部工作由本人独立完成；下表按模块列出，便于对照提交历史。

| 模块 | 负责人 | 对应提交 |
|---|---|---|
| 包骨架 / 构建 / 依赖 | chancy-lee | `chore: 删除 rm_template 模板残留`、`build: 补全 nav_msgs/tf2_ros 依赖` |
| 参数化 | chancy-lee | `feat(config): 几何/限幅/PID/速度模式全部参数化` |
| 四轮 PID / 逆运动学 / 里程计 / 世界系速度（选做 4~7） | chancy-lee | `feat(chassis): ...` |
| 代码风格 / 文档 | chancy-lee | `style(docs): 统一 Google 风格并更新 README` |

## Known limitations

- 里程计为纯轮式航位推算，长时间会漂移；未做 IMU 融合。
- `odom_mode` 修改后需重启控制器，运行时不支持在线切换。
- 世界系速度控制的方向精度依赖里程计航向精度。

## Bugs & Feature Requests

Please report bugs and request features using the [Issue Tracker](https://github.com/IL-CY/hero_chassis_controller/issues).

[ROS]: http://www.ros.org
