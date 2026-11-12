# hero_chassis_controller

RoboMaster 英雄机器人底盘控制器（DynamicX 梯队队员考核 · 选做部分）。

以 [rm_template](https://github.com/gdut-dynamic-x/rm_template) 为模板创建的 ros_control 控制器插件。

**Keywords:** RoboMaster, ROS, ros_control, PID, chassis, controller

### License

The source code is released under a [BSD 3-Clause license](LICENSE).

**Author: chancy-lee<br />
Affiliation: [DynamicX](https://github.com/gdut-dynamic-x)<br />
Maintainer: chancy-lee, lichengxi2@mails.gdut.edu.cn**

The hero_chassis_controller package has been tested under [ROS] Noetic on Ubuntu 20.04.

## Overview

- 继承 `controller_interface::Controller<hardware_interface::EffortJointInterface>` 的底盘控制器
- 四个麦克纳姆轮各使用一个 `control_toolbox::Pid` 做速度闭环
- 订阅 `/cmd_vel`，用麦轮逆运动学计算四个轮子的期望转速（第 5 题）

## Installation

### Building from Source

#### Dependencies

- [Robot Operating System (ROS)](http://wiki.ros.org) (middleware for robotics)
- `control_toolbox`, `controller_interface`, `hardware_interface`, `pluginlib`, `geometry_msgs`

#### Building

        cd catkin_workspace/src
        git clone https://github.com/IL-CY/hero_chassis_controller.git
        cd ../
        catkin build hero_chassis_controller

## Usage

控制器通过 `controller_manager` 加载：

        rosparam load config/controllers.yaml
        rosrun controller_manager spawner controller/hero_chassis_controller

## Config files

Config file folder `config/`

* **controllers.yaml** 控制器类型与四个轮子的 PID 参数（`p` / `i` / `d` / `i_clamp`）。

## Dynamic reconfigure

PID 增益写在 `config/controllers.yaml` 的 `pid_fl` / `pid_fr` / `pid_bl` / `pid_br` 四组里，
`control_toolbox::Pid::init()` 会自动开启动态参数服务，所以运行时可以直接用 rqt_reconfigure 调：

        rosrun rqt_reconfigure rqt_reconfigure

## Directory structure

        hero_chassis_controller/
        ├── CMakeLists.txt
        ├── package.xml
        ├── hero_chassis_controller_plugins.xml   # 插件导出
        ├── config/controllers.yaml               # 控制器参数
        ├── include/hero_chassis_controller/
        │   └── hero_chassis_controller.h
        └── src/
            └── hero_chassis_controller.cpp

## Bugs & Feature Requests

Please report bugs and request features using the [Issue Tracker](https://github.com/IL-CY/hero_chassis_controller/issues).


[ROS]: http://www.ros.org
