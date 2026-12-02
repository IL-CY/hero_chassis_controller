# hero_chassis_controller

RoboMaster 英雄机器人底盘控制器（DynamicX 梯队队员考核 · 选做部分）。

以 [rm_template](https://github.com/gdut-dynamic-x/rm_template) 为模板创建的 ros_control 控制器插件。

**Keywords:** RoboMaster, ROS, ros_control, PID, mecanum, odometry, tf2, chassis controller,rm_hw

### License

The source code is released under a [BSD 3-Clause license](LICENSE).

**Author: chancy-lee<br />
Affiliation: [DynamicX](https://github.com/gdut-dynamic-x)<br />
Maintainer: chancy-lee, lichengxi2@mails.gdut.edu.cn**

The hero_chassis_controller package has been tested under [ROS] Noetic on Ubuntu 20.04.

## Overview

继承 `controller_interface::Controller<hardware_interface::EffortJointInterface>` 的麦轮底盘控制器，
运行在 `gazebo_ros_control` 里，或者通过rm_hw操作实际电机，完整实现「速度指令 → 四轮力矩 → 里程计」的闭环：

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
| 选做 4 | 四轮各一个 `control_toolbox::Pid` 速度环，输出力矩限幅 ±5 N·m（电机为0.3） | `update()` |
| 选做 5 | 麦轮逆运动学（`k = 0.4`）、等比缩放限速、`/cmd_vel` 超时停车 | `update()` |
| 选做 6 | 正运动学（逆解矩阵转置）、位姿积分、发 `/odom` 与 `odom->base_link`（tf2） | `publishOdometry()` |
| 选做 7 | 世界坐标系速度控制：tf2 查询后按 `R(-yaw)` 转到车体系，`odom_mode` 开关 | `odom2Base()` |
| 选做 8 | `teleop_twist_keyboard` 键盘操控 | 见下文 |

## Installation

### Dependencies

- [Robot Operating System (ROS)](http://wiki.ros.org) Noetic
- `control_toolbox`, `controller_interface`, `hardware_interface`, `pluginlib`
- `geometry_msgs`, `nav_msgs`, `tf2`, `tf2_ros`
- 仿真环境：`rm_description_for_task`、`rm_gazebo`
- `rm_hw`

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
# 底盘坐标系（第 5 题）：linear.x = 车头方向
odom_mode: false

# 世界坐标系（第 7 题）：linear.x = odom 的 +x方向，与车头朝向无关
odom_mode: true
```

参数在 `init()` 读取，**改完需重启控制器**（`roslaunch` 重启即可）。

## Dynamic reconfigure

PID 增益写在 `controllers.yaml` 的 `pid_fl` / `pid_fr` / `pid_bl` / `pid_br` 四组里，其中rm_hw与gazebo的PID参数不同，默认写入rm_hw,gazebo参数在末尾注释中
`control_toolbox::Pid::init()` 会自动开启动态参数服务，运行时可直接用 rqt_reconfigure 调：（调试完成后写入yaml配置文件）

```bash
rosrun rqt_reconfigure rqt_reconfigure
rosrun rqt_plot rqt_plot     /joint_states/velocity[0]、/odom/pose/pose/position/x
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
│   └──hw/hero_hw.yaml                    # rm_hw参数（actuator）
├── launch/hero_chassis_controller.launch # 仿真 + 控制器
│   └──hero_chassis_controller_hw.launch # rm_hw + 控制器
├── include/hero_chassis_controller/
│   └── hero_chassis_controller.h
└── src/
    └── hero_chassis_controller.cpp       # 逆解 / PID / 正解 / 里程计 / 世界系速度
```


## Bugs & Feature Requests

Please report bugs and request features using the [Issue Tracker](https://github.com/IL-CY/hero_chassis_controller/issues).

[ROS]: http://www.ros.org

---

# 附录：电机与 rm_hw 笔记

整理自学习笔记，最后附调试电机遇到的问题及解决

### 1.简单了解电机常识

**分数:5**

**要求:**

1. 理解电流与输出扭矩的关系
   - 磁场不饱和：T=Kt * I （线性）
   - 磁场饱和：Kt 下降，（非线性）
   - 产生反电动势E ＝ Ke * ω
   - 电路方程：
     - V ＝ I*R + Ke*ω
     - I  ＝（V - Ke*ω）/  R
     - T  ＝  Kt * I

| 工况 | 转速ω | 电流I | 扭矩T |
|---|---|---|---|
| 堵转 | 0 | 最大=V/R | 最大（堵转扭矩） |
| 中间转速 | 中等 | 中等 | 中等 |
| 空载（无阻力） | 最大 | 接近0 | 约0 |

```text
        扭矩 T
      │● 堵转点（扭矩最大，转速 0）
      │  ╲
      │    ╲
      │      ╲
      │        ╲
      └──────────●──── 转速 ω
             空载点（转速最高，扭矩 0）
```
   - 力矩指令 → 电调 → 电流 → 电机 → 扭矩


2. 理解减速箱提高扭矩的代价
   - 核心关系
     - ω_out = ω_in / N          （转速除以减速比）
     - T_out = η · N · T_in      （扭矩乘以减速比，η 是效率）
     - P_out = η · P_in          （功率守恒，只损失效率）
   - 代价
       - 转速下降
       - 效率损耗（η）
       - 背隙（齿隙）
       - 增加，摩擦/死区
       - 重量体积增加
       - 增加成本与故障点（磨损）
   - 好处
       - J_等效 = J_电机 + J_负载 / N²  (N越大，“感觉”负载更轻，加速更快)
       
       
3. 理解编码器的安装位置与校准条件
   - 安装位置
```text
        编码器A                减速箱                                  编码器B
          │                    │                    │
  [电机转子] ──── 高速端 ──── [齿轮组] ──── 低速端 ──── [关节/轮子]
          │                                          │
         测电机转角                                                                                   测关节转角
```

| 对比项 | 电机侧编码器（A） | 输出侧编码器（B） |
| --- | --- | --- |
| 测量对象 | 转子转角 | 关节转角 |
| 分辨率（折算到关节） | 高（÷N 后更细） | 取决于编码器本身 |
| 能否看到齿隙/齿轮误差 | ❌ 看不到（在传动链之后） | ✅ 能直接看到 |
| 安装难度 | 容易（集成在电机里） | 难（要装在同轴） |
| 成本 | 低（电机自带） | 高（额外一个） |
| 常见场景 | RM 电机（M3508/M2006） | 高精度云台、机械臂 |

   - 校准条件
        - 为什么需要校准：增量式或单圈绝对式编码器，得不到“现在位置”

| 条件 | 说明 |
| :--- | :--- |
| 1.机械零位可复现 | 有参考点：限位块、机械挡块、标记孔。 |
| 2.同一方向接近 | 必须从同一侧转到零点（因为齿隙） |
| 3.上电位置在安全范围内 | 校准前关节不能越过限位，否则撞坏 |
| 4.方向一致 | 编码器计数方向要和物理正方向一致，否则 setGains/PID 反向 |
| 5.offset存进参数 | 校准得到的偏移量要写进yaml/参数服务器，上电直接用 |


   - 标准校准流程
    1. 断电/使能关闭，手动把关节推到机械零位
    2. 读取当前编码器值 raw
    3. 计算 offset = 0 − raw（或目标零位 − raw）
    4. 把 offset 写入参数：/joint_offset
    5. 上电后：关节角度 = raw + offset
    6. 验证：转到 90° 位置，读数应接近 90°
   
    
4. 了解齿隙与死区对控制的影响

   ①齿隙：齿轮啮合必须留间隙，换向时要先走完这段「空行程」输出轴才响应，造成滞后与误差。

   ②死区：[齿隙死区、摩擦死区、电气死区]——指令小于阈值时执行器不动作。

   - 静态误差
   - 换向滞后
   - 极限环振荡/抖动
   - 积分饱和
   - D项放大噪声【齿隙造成位置跳变，D把它当“快速变化”】（输出抖动，电机嚎叫）

   ③解决：

   - PID做死区补偿（前馈）（u＝PID+u0）
   - 机械精度（齿隙补偿）  换向时额外加一段“空行程”补偿量
   - 摩擦前馈             加f
   - 输出侧编码器     直接测齿隙，用闭环反馈吃掉它
   - 机械改进    消除齿隙、预紧弹簧
   - 降低增益     P减小、I加限幅、避免极限环

**参考资料：**

- Motor Structure and Installation:bilibili
- Motor-Encoder-Backlash Introduction:bilibili
- M3508:rm-bbs-wiki
- C620:rm-bbs-wiki

---

### 2.使用CAN报文控制电机

**分数:15**

**要求:**

1. 了解CAN总线通信
   
   1. CAN通信特点
      - 差分信号（H/L双线） -> 抗干扰
      - 多节点，广播式，通过ID过滤
      - 显性（逻辑0）-=- ， 隐性（逻辑1）---
   2. 帧的类型
      - 数据帧     向外传输数据
      - 遥控帧     向远端节点请求数据
      - 错误帧     向远端节点通知校验错误，请求重新发送上一条数据
      - 过载帧     通知远端节点，未完成接受数据准备
      - 帧间隔     用于将数据帧及遥控帧与前面的帧分离开来
      - 扩展帧 （扩展数据帧，扩展遥控帧）（前面叫标准帧）
   3. 标准数据帧
      0.总线空闲
      1.帧起始     1Bit
      2.仲裁场     12Bit
         - ID      11Bit    ID越小，优先级越高（数据竞争）【0x000~0x7ff】
         - RTR(Remote Transmission Request)     遥控帧格式标记，必须为显性电平0
         
      3.控制场     6Bit    存放DLC（数据长度）
         - IDE(Identifier Extension)    1Bit    扩展帧格式标记，必须为显性电平0
         - r0    1Bit    保留位，必须为显性电平0
         - DLC   4Bit    数据长度（字节），CAN协议中为0~8byte；接收方对 DLC>8 按 8 字节处理，不报错
         
      4.数据场     (0~8)*8Bit  CAN发送的数据内容
      5.CRC场      16Bit
         - CRC     15Bit   自动生成的校验码
         - CRC delimiter  1Bit   标识结束，必须为隐性电平1
         
      6.应答场（回复段）     2Bit
         - ACK  1Bit    有数据接收则显0，无则隐1
         - ACK delimiter  1Bit  标识结束，必须为隐性电平1
         
      7.帧结尾     7Bit    都是隐性电平1
      0.帧间隔
      
   4. 标准遥控帧
      - 相比数据帧，无数据段
      - 仅在仲裁段 RTR 上为隐性电平1（即数据帧的显性电平0优先）
      
   5. 扩展数据帧
      - 相比数据帧，仲裁场与控制场结构不同（仲裁场 32 位：11 位基本 ID + SRR + IDE + 18 位扩展 ID + RTR）
   6. 扩展遥控帧
2. 通过说明书了解数据的格式与字段含义，以及指令值与电流、力矩的换算关系
   1. M3508 + C620 
   
   2. 接收报文

| 标识符 | 控制的电机 | 反馈ID |
| --- | --- | --- |
| 0x200 | ID 1、2、3、4 | 0x201～0x204 |
| 0x1FF | ID 5、6、7、8 | 0x205～0x208 |

   
     - DLC 8byte，一个控制帧装4台电机，每台电机占2字节：高8位 + 低8位
     - 指令与电流的换算
          - 指令值范围：-16384 ~ +16384   对应电流：-20A ~ +20A
          - 电流 = 指令值*20 / 16384
          - 力矩T = Kt × Iq
   3. 反馈报文
     - 标识符:      0x200 + 电调ID（如：ID=1,则标识符为0x201）
     - DLC 8byte
     - 数据
        DATA[0] 转子机械角度高 8 位。角度值范围：0 ~ 8191 （对应 0~360°）
        DATA[1] 转子机械角度低 8 位。角度值范围：0 ~ 8191 （对应 0~360°）
        DATA[2] 转子转速高 8 位（单位：rpm）
        DATA[3] 转子转速低 8 位（单位：rpm）
        DATA[4] 实际转矩电流高 8 位
        DATA[5] 实际转矩电流低 8 位
        DATA[6] 电机温度（单位：℃）
        DATA[7]
        电机错误码：
        0：无异常
        1：无法访问电机中的存储芯片（仅开机自检）
        2：电调供电电压过高（仅开机自检）
        3：电机三相线未接入
        4：与电机相连的数据线中位置传感器数据丢失
        5：电机温度异常或过高 (≥180℃)
        7：电机校准失败
        若同时存在多个警告或异常状态，优先反馈级别更高（数值更小）的错误码。
        8：电机过热 (≥125℃)
   4. 指令值(-16384~+16384) -> 电流(-20A~+20A) -> 力矩(N·m)
     1. 电流Iq = 指令值*20 / 16384
     2. 扭矩T = Kt * Iq
       - M3508的Kt ≈ 0.0156 N·m/A（转子侧；经 19.2032 减速后关节侧 ≈ 0.3 N·m/A）
       
   5. 完整示例
```text
        1. 发：
           ID: 0x200
           Data: 03 E8 00 00 00 00 00 00
                 └─┬─┘ └─────┬───────┘
                电机1=1000   电机2/3/4=0
        2.收：
          can0  201   [8]  1F 8A 03 E8 00 64 28  00
                           └─┬─┘ └─┬─┘ └─┬─┘  |
                            角度     转速      电流      温度
```
   
3. 正确完成实物接线（可向控制组队员寻求帮助）
  1. 接线
```text
             24V 电源
               │
         ┌─────┴─────┬──────────┐
         │           │          │
        C620#1     C620#2     C620#N
        (ID=1)     (ID=2)
          │           │
        M3508      M3508
          │           │
         ═╪═══════════╪═══════════ CAN_H（双绞）
         ═╪═══════════╪═══════════ CAN_L
          │           │
         120Ω         ...        120Ω（总线两端）
          │
        USB-CAN 适配器
          │ USB
        电脑 → can0
```
4. 使用 cansend 循环发送控制报文实现电机正反转（实物操作必须有控制组队员在场)
5. 使用candump接收并解析反馈帧，得到转速、电流、温度

```bash
  1. 启动can0接口
        ip link set can0 down
        ip link set can0 type can bitrate 1000000
        ip link set can0 up
        ip -details link show can0
        (成功：state ERROR-ACTIVE，否则检查接线/终端电阻)
```
  
  2. 接收并解析反馈
    1. 看原始帧
```bash
        candump can0
        # 输出:can0 201  [8]  1F 8A 03 E8 00 64 28 00
        
    2. 通过脚本解析
        candump can0 | python3 decode_can.py --gear 19 --kt 0.02
```
  3. 正反转
```bash
    # 循环发
          #常见数据
            - +0.5A 019A
            - +1A   0333
            - +2A   0666
            - +3A   099A
            - +5A   1000
            - -1A   FCCD
            - -2A   F99A
            - -3A   F666
            - -5A   F000
        
    # 正转(+2A)
        while true; do cansend can0 200#0000000000000666; sleep 0.02; done
        
    # 反转(-2A)
        while true; do cansend can0 200#000000000000F99A; sleep 0.02; done
    # 脚本发送
        脚本发送 
    # 停止
    # 先 Ctrl + C，再发一帧零
        cansend can0 200#0000000000000000
```
  
**参考资料：**

- CAN bus:wiki
- SocketCAN Tutorials:elinux
- M3508:rm-bbs-wiki
- C620:rm-bbs-wiki

---

### 3.理解interface 的注册与使用

**分数:10**

**要求:**
0. 完整运行流程
  1. roscore                    | 启动master & 参数服务器
  2. roslaunch                  | 把param写入服务器
  3. rm_hw                      | 创建RmRobotHW & RmRobotHWLoop
    4. RmRobotHW::init()
      - 读参数
      - 建立CanBus
      - 加载 urdf
      - 注册actuator级接口，经transmission loader注册joint级接口
      - 设置关节限位

    5. RmRobotHWLoop
      - 创建ControllerManager
      - 起实时循环线程
    
  6. controller_spawner         | 请求controller_manager加载控制器
  
  7. pluginlib
    - 加载libhero_chassis_controller.so
    - 实例化控制器
    
  8. 控制器init()               | getHandle
  9. controller_spawner        | 请求启动控制器
  10. 循环线程
    - 周期性调用    read -> update ->write
    
  11. CanBus::read()            | 读反馈帧，解析
  12. transmission              | actuator <--> joint
  13. ControllerManager::update()
    - 调用控制器update(){ getVelocity -> IK -> PID -> setCommand(effort) }
  14. RmRobotHW::write()        | 关节命令 -> actuator力矩
  15. CanBus::write()           | 打包指令帧
  16. SocketCAN                 | 发送


1. 理解 hardware_interface 在ros_control中的位置与职责

  - 控制器 hero_chassis_controller

| getHandle/setCommand

  - 接口 hardware_interface::EffortJointInterface  ->资源表,提供接口

| registerInterface

  - RobotHW(RmRobotHW/RmRobotHWSim) ->read()/write()

|

  - CAN总线<->M3508<->C620 / Gazebo仿真
  
  
2. 理解 EffortJointInterface 的注册方式(transmission loader)
```xml
  1. rm_description_for_task/hero.xacro 写入transmission信息
    <transmission name="left_front_wheel_trans">
        <type>transmission_interface/SimpleTransmission</type>
        <actuator name="left_front_wheel_motor">
          
            <hardwareInterface>hardware_interface/EffortJointInterface</hardwareInterface>
          
            <mechanicalReduction>19.2032</mechanicalReduction>
        </actuator>
        <joint name="left_front_wheel_joint"/>
    </transmission>
```
     - 提供硬件接口，提供调用read()/write()
     - 可以写力矩进EffortJointInterface
  
  2. loader根据urdf（xacro）自动注册到RmRobotHW  (rm_hw/parse.cpp)
    1. RobotHW构造loader
    2. 解析urdf，即 2.1
      - 读取<transmission>元素
    3. 加载传动实现，得到换算模型（pluginlib按传动类型加载实现）
    4. 生成并登记interface
      - 生成双向转换接口（actuator <--> joint）
      - 把接口放入外部容器
      - 调用RobotHW的注册入口，将关节级接口（JointInterface、EffortJointInterface）挂到RobotHW上——————每个关节成为一条资源，“注册的实质”
    5. 取回并缓存句柄
      - 从RobotHW取出刚刚注册好的EffortJointInterface，遍历资源名，逐个取得句柄，存入RobotHW里的句柄列表（供后续清零/限幅使用）
    
  3. read() vs write() 数据流
    - read() :映射
      CAN反馈->actuator状态 => act_to_jnt_state_->propagate() =>joint状态
    - write():
      joint 命令 => jnt_to_act_effort_->propagate() => 限幅clamp => CANBus::write() => CAN帧
3. 以你写的hero_chassis_controller 为例，说明控制器如何取得handle,并通过它读取状态、写入命令

```text
RobotHW（仿真/实车）
│
│  准备内存：double pos[4], vel[4], eff[4], cmd[4];
│
│  构造句柄：
│    JointStateHandle("left_front_wheel_joint", &pos[0], &vel[0], &eff[0])
│         ↓ 再加一个 &cmd[0]
│    JointHandle fl_handle
│         ↓
│    EffortJointInterface::registerHandle(fl_handle)   → 存进 std::map资源表
│
└──────────────────────────────────────────────────────┐
                                                       │
你的控制器                                              │
│                                                      │
│  init():  fl_ = interface->getHandle("...")  ◄───────┘  查表，复制句柄
│              ↓
│           fl_ 里存的指针  ──────────────┐
│                                        │
│  update(): fl_.getVelocity()  → *vel_ │  读的是 RobotHW 的内存
│            fl_.setCommand(x)  → *cmd_ │  写的是 RobotHW 的内存
│                                        │
└────────────────────────────────────────┘
```


**参考资料:**

- ros control
- hardware interface:github-wiki
- transmission_interface:github-wiki

务必好好体会仓库中的示例代码，理解它
将对你的考核有极大帮助

[simple_chassis_controller]

---

### ② 4.理解rm_hw 的设计思路

**分数:15**

**要求:**

1. 理解RmRobotHw、RmRobotHLoop的类成员意义
  1. RmRobotHW成员
    1. 接口
      - act_state_interface_：执行器状态pos/vel/eff/temp
      - effort_act_interface_：执行器力矩命令（由controller写入）
      - imu_sensor_interface_、rm_imu_sensor_interface_：IMU数据
      - robot_state_interface_、gpio_*_interface_、tof_radar_interface_、act_extra_interface_：团队扩展专用接口
    2. 传动
      - transmission_loader_：从URDF注册传动
      - robot_transmissions_：生成传动接口容器
      - act_to_jnt_state_
      - jnt_to_act_effort_：关节命令 → 执行器力矩
    3. 限幅
      - effort_jnt_saturation_interface_：硬限位
      - effort_jnt_soft_limits_interface_：软限位
      - effort_joint_handles_：全部effort关节句柄（用于无控制器运行时清零、限幅）
    4. CAN总线
      - can_buses_(vector<CanBus*>)每条总线一个对象，支持多总线
    5. 数据表
      - type2act_coeffs_：按电机型号(type)索引的系数表
      - bus_id2act_data_：总线 -> 电机ID -> ActData（存实时状态数据）
    6. URDF
      - urdf_string_：给传动加载器
      - urdf_model_：给关节限位
    7. 调试/服务
      - actuator_state_pub_、service_server_：发布/actuator_states、IMU开关服务

  2. RmRobotHWLoop
    - 成员
      - nh_
      - loop_thread_：独立线程（不占ROS回调线程）
      - loop_running_：控制线程是否退出
      - loop_hz_：控制频率
      - elapsed_time_：本周期实际耗时，作为period传给控制器
      - last_time_：上周期时刻，用来计算elapsed_time_
      - cycle_time_error_threshold_：周期超时的告警阈值
      - controller_manager_：（加载/启动/更新控制器）
      - hardware_interface_：RmRobotHW的共享指针
    - update()的步骤
      1. 取clock::now()，算elapsed_time_，得到真实period
      2. 与期望周期比，超阈值ROS_WARN（监控实时性）
      3. hardware_interface_->read(now,elapsed)：读CAN，刷状态
      4. controller_manager_->update(now,elapsed)：跑控制器的update()
      5. hardware_interface_->write(now,elapsed)：换算、限幅、发CAN
      6. sleep_until(周期末)：保证固定频率

2. 学习其中 EffortJointInterface 的注册方式，并思考你写的hero_chassis_controller 如何通过它与RmRobotHw 交互
  1. EffortJointInterface的注册方式（先actuator,再joint）
    1. 执行器级接口（在parseActuatorData里）
        registerInterface(&act_state_interface_);   //执行器状态
        registerInterface(&effort_act_interface_);  //执行器力矩命令
        数据源是yaml（actuator列表），不是urdf
    2. 关节级接口（在setupTransmission里，由loader自动完成）
        ① new TransmissionInterfaceLoader(this, &robot_transmissions_)
        ② loader->load(urdf_string_)
             └─ 解析 <transmission>，按 <hardwareInterface> 标签
                在 this 上注册 JointStateInterface / EffortJointInterface
             └─ 同时建立 act_to_jnt_state_ 与 jnt_to_act_effort_
        ③ this->get<EffortJointInterface>() → 取回接口
        ④ 遍历资源名 → getHandle → 存入 effort_joint_handles_
  2. 交互方式
```text
    【初始化】
你的 init():
    fl_ = effort_joint_interface->getHandle(.)
         └─ 查的是 loader 刚注册的 EffortJointInterface 的资源表

【每周期】
RmRobotHW::read()                                    [hardware_interface.cpp]
    ├─ can_buses_ 逐个 read()  → ActData.pos/vel/effort
    ├─ act_to_jnt_state_->propagate()  → 刷进关节数据（句柄指针所指）
    └─ effort_joint_handles_ 全部 setCommand(0)   ← 无控制器时防乱动

ControllerManager::update()
    └─ 你的 update():
          getVelocity()
          computeCommand(...)
          setCommand(effort)

RmRobotHW::write()                                   [hardware_interface.cpp]
    ├─ jnt_to_act_effort_->propagate()   → 关节命令 ÷ 减速比 = ActData.cmd_effort
    ├─ enforceLimits()                   → 关节限幅
    ├─ jnt_to_act_effort_->propagate()   → 限幅后再换算一次
    └─ can_buses_ 逐个 write()           → 打包成 CAN 帧
```
    
3. 对照 2.使用CAN 报文控制电机，说明CanBus 中反馈帧与指令帧的转换
  1. 反馈帧（read() -> frameCallback）
        candump can0
        示例输出:can0 201  [8]  1F 8A 03 E8 00 64 28 00
      
    - data[0][1]  位置(rad)
        - 原始值：q_raw（0~8191） 
        - 换算系数：act2pos = 2π/8192
    - data[2][3]  速度(rad/s) 
        - 原始值：qd_raw（rpm） 
        - 换算系数：act2vel = 2π/60
    - data[4][5] 力矩(N·m)
        - 原始值：cur（int16） 
        - 换算系数：act2effort = 20/16384 × Kt
    - data[6]    温度(℃)
    - 系数来自yaml（actuator_coefficient.yaml）
  2. 指令帧打包（write()）
    1. 两个缓冲先整体清零（rm_frame0_ 0x200、rm_frame1_ 0x1FF）
    2. 跳过 halted(停机) 的电机
    3. 换算+限幅：cmd = minAbs(effort2act*exe_effort,max_out)
    4. id = can_id - 0x201，id < 4 写 rm_frame0_，4 ≤ id < 8 写 rm_frame1_
    5. 按大端写入，拆开cmd：data[2*id] = cmd >> 8,data[2*id+1] = cmd
    6. 只有写过的帧才发送（has_write_frame0/1）

**参考资料：**

- rm_hw
- rm_hw namespace:rm-control-docs
- socketcan interface:wiki

---

###  5.完善工作空间与功能包

**分数:10**

**要求:**

1. 在任务一的工作空间中，继续设计本次任务中包的架构与依赖关系，并说明设计依据
  1. 架构
    控制器
     ↓ pluginlib 加载
  controller_manager
     ↓ 需要 RobotHW
  硬件层：仿真 rm_gazebo/rm_robot_hw_sim ｜ 实车 rm_hw/RmRobotHW
     ↓
  模型层：rm_description_for_task（URDF）
  
  2. 依赖
    - 新增依赖：<exec_depend> rm_hw
2. 正确填写CMakeLists.txt,package.xml,README.md,在完成后面的需求时记得更新
3. 说明控制器的复用性，以及如何区分仿真和实车
  - 区分维度对照
    - 硬件实现
        - 仿真：rm_gazebo/rm_robot_hw_sim (RmRobotHWSim)
        - 实车：rm_hw (RmRobotHW + CanBus)
    - launch
        - 仿真：hero_chassis_controller.launch
        - 实车：hero_chassis_controller_hw.launch
    - 参数控制参数
        - 同一份
    - 控制器 .so
        - 同一份
    - 依赖声明
        - 仿真：<exec_depend>rm_gazebo</exec_depend>
        - 实车：<exec_depend>rm_hw</exec_depend>

**参考资料：**

- catkin/CMakeLists.txt catkin/package.xml pluginlib

---

### 6.使用PID控制电机的速度

**分数:25**

**要求:**

1. 正确编写config文件和launch文件
  - config/hw/hero_hw.yaml
  - launch/hero_chassis_controller_hw.launch
  
2. 成功启动rm_hw并加载
  - 启动
    - 上位机执行：ip link set can0 up type can bitrate 1000000
    - 再执行：roslaunch hero_chassis_controller hero_chassis_controller_hw.launch
    
  - CHECK
   - 确认控制器是否 running
    - rosservice call /controller_manager/list_controllers
    
   - 执行器状态（rm_hw 私有话题，100Hz）
    - rostopic echo -n1 /actuator_states | head -20
    
   - 关节状态（由 joint_state_controller 发布）
    - rostopic echo -n1 /joint_states
   
   - 里程计和tf
    - rostopic echo -n1 /odom
    - rosrun tf tf_echo odom base_link
   
3. 订阅 /cmd_vel,解算后驱动M3508电机正反转（实物操作必须有控制组队员在场）
  0. 确认静止
        - rostopic pub -r 20 /cmd_vel geometry_msgs/Twist "{}"
  1. 正转
        - rostopic pub -r 20 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.1}}"
  2. 反转
        - rostopic pub -r 20 /cmd_vel geometry_msgs/Twist "{linear: {x: -0.1}}"
  3. 停车
        - rostopic pub -r 20 /cmd_vel geometry_msgs/Twist "{}"
        
4. 使用PlotJuggler、 RViz观测电机运行数据，依据数据判断异常行为、调试控制参数(例如pid)
  - 启动PlotJuggler
    - source /opt/ros/noetic/setup.bash
    - source ~/ros_ws/hero_ws/devel/setup.bash
    - rosrun plotjuggler plotjuggler
  - rqt_reconfigure调参
    - rosrun rqt_reconfigure rqt_reconfigure
  - rviz
    - rosrun rviz rviz
  - rqt_plot
    - rosrun rqt_plot rqt_plot 
    
**参考资料:**

- actuator coefficient
- rm hw hw config template:rm hw
- Plot Juggler:wiki
- rviz:wiki

---

###  7.理解 actuator与joint 的映射关系

**分数:20**

**要求:**

1. 理解joint与actuator的区别，以及为什么需要transmission
  - joint：关节，抽象概念，机器人运动的关节
  - actuator：执行器 = 电机 + 编码器
  - transmission：进行比例映射
    - reduction换算
       控制器输出关节力矩 eff -> transmission 算成 eff/N 下发给电调 -> 电机出力矩 -> 机械减速器放大 N 倍 -> 关节力矩回到 eff
    - 左右差异，reduction 左+右-
   - 分层解耦：更换不同reduction电机，只需更改transmission，实现控制器的复用
   - 控制器中
        joint:     left_front_wheel_joint   type=continuous, axis=(0,1,0)
        actuator:  left_front_wheel_motor   bus=can0, id=0x201, type=rm_3508
        连接者:    left_front_wheel_trans    reduction = 19.2032

2. 说明joint 与actuator之间位置、速度、力矩的换算关系
  - 换算公式（来自transmission_interface/SimpleTransmission）
   - Pos:  jnt = act / N + offset | act = (jnt - offset) * N
   - Vel:  jnt = act / N          | act = jnt * N
   - Eff:  jnt = act * N          | act = jnt / N

**参考资料:**

- urdf/joint:roswiki
- transmission interface:roswiki

---

###  8.调试遇到的问题
1. can0接触不良，更换成为can1，修改hero_hw.yaml
2. rm_hw 缺少必要参数thread_priority，导致controller_manager失败
3. 电机电流过大 max_effort: 5.0(≈16 A)改为0.3
4. P值过大（原p=10），电机高频振动；过小（如p=0.1）又导致力矩过小，在死区内
5. 容器启动时未授权，docker ros1 start前xhost +local:root
6. 电机id为4
7. 残留 rm_hw 抢 can1，启动前 pgrep -x rm_hw && pkill -x rm_hw
8. 低通滤波器截至频率 lp_cutoff_frequency: 20
9. 宿主机才能sudo ip link set...
