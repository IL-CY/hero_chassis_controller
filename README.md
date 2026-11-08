# hero_chassis_controller

## Overview

RoboMaster 英雄机器人底盘控制器（DynamicX 梯度队员考核 · 选做部分）。以
[rm_template](https://github.com/gdut-dynamic-x/rm_template) 为模板创建的 ROS 功能包。

**Keywords:** RoboMaster, ROS, ros_control, chassis, controller

### License

The source code is released under a [BSD 3-Clause license](LICENSE).

**Author: chancy-lee<br />
Affiliation: [DynamicX](https://github.com/gdut-dynamic-x)<br />
Maintainer: chancy-lee, lichengxi2@mails.gdut.edu.cn**

The hero_chassis_controller package has been tested under [ROS] Noetic on Ubuntu 20.04. This is research code, expect
that it changes often and any fitness for a particular purpose is disclaimed.

![Example image](doc/example.jpg)

## Installation

### Building from Source

#### Dependencies

- [Robot Operating System (ROS)](http://wiki.ros.org) (middleware for robotics)
- [Eigen] (linear algebra library)
- `roscpp`, `sensor_msgs`, `std_srvs`
- `controller_interface`, `hardware_interface`, `pluginlib`, `control_toolbox`（实现底盘控制器时）

        sudo rosdep install --from-paths src

#### Building

To build from source, clone the latest version from this repository into your catkin workspace and compile:

        cd catkin_workspace/src
        git clone https://github.com/IL-CY/hero_chassis_controller.git
        cd ../
        catkin build hero_chassis_controller

### Running in Docker

本包在 Docker 容器（ROS Noetic）中开发运行：

        docker exec -it ros1 bash
        source /opt/ros/noetic/setup.bash
        cd ~/ros_ws/hero_ws
        catkin build hero_chassis_controller

### Unit Tests

Run the unit tests with

        catkin test hero_chassis_controller

### Static code analysis

`roslint` 在构建时自动执行（`CMakeLists.txt` 中的 `roslint_cpp()`）。

## Usage

Run the main node with

        roslaunch hero_chassis_controller hero_chassis_controller.launch

## Config files

Config file folder `config/`

* **default.yaml** 默认参数，`subscriber_topic`：订阅话题名。

## Launch files

* **hero_chassis_controller.launch:** 加载默认参数并启动 `hero_chassis_controller` 节点。

* **hero_chassis_controller_overlying_params.launch:** 演示「默认参数 + 用户覆盖参数」的加载方式，可通过
  `overlying_param_file` 指定覆盖参数文件。

## Nodes

### hero_chassis_controller

Reads temperature measurements and computes the average.

#### Subscribed Topics

* **`/temperature`** ([sensor_msgs/Temperature])

  The temperature measurements from which the average is computed.

#### Services

* **`get_average`** ([std_srvs/Trigger])

  Returns the current average. For example, you can trigger it from the console with:

        rosservice call /hero_chassis_controller/get_average

#### Parameters

* **`subscriber_topic`** (string, default: "/temperature")

  The name of the input topic.

## Bugs & Feature Requests

Please report bugs and request features using the [Issue Tracker](https://github.com/IL-CY/hero_chassis_controller/issues).


[ROS]: http://www.ros.org

[Eigen]: http://eigen.tuxfamily.org

[std_srvs/Trigger]: http://docs.ros.org/api/std_srvs/html/srv/Trigger.html

[sensor_msgs/Temperature]: http://docs.ros.org/api/sensor_msgs/html/msg/Temperature.html
