/*
 * 4. 使用 PID 控制轮子的速度
 1. 一个PID对应控制一个轮子（共四个PID）
 2. 使用 control_toolbox 的 PID 控制器
 3. 可在配置文件中设定 PID 的各个参数
 4. 会使用 rqt 的 rqt_plot 和 rqt_reconfigure 调整得到合适的PID参数
 5. 理解 control_toolbox::Pid 类

 * 5. 使用逆运动学计算各个轮子的期望速度
 1. 底盘坐标系定义参考仿真中的base_link
 2. 接收 /cmd_vel 上的 geometry_msgs/Twist 数据，将他视为底盘坐标系下的速度指令，计算各个轮子的期望转速

 * 6. 使用正运动学实现里程计
 1. 根据轮子的实际速度计算底盘的速度，并进行叠加实现里程计
 2. 将数据发以 nav_msgs/Odometry 发布到 topic "/odom" 上
 3. 将数据处理为坐标变换关系： "odom" 到 "base_link"

 * 7. 使用tf计算实现世界坐标下的速度控制
 1. 已实现 5. 使用逆运动学计算各个轮子的期望速度 和 6. 使用正运动学实现里程计
 2. 将 topic "/cmd_vel" 中的速度指令视为世界坐标系下("odom" 或者 "map")， 通过 tf 变换到 底盘坐标系后执行。
 3. 可在配置文件中设定 “底盘坐标系速度模式” ( 即5. 使用逆运动学计算各个轮子的期望速度) 和 “全局坐标系速度模式” 两个模式

 流程：
 [/cmd_vel] -> [odom->base_link] -> 逆运动学 -> 期望速度 -> PID -> effort
 实际速度 -> 正运动学 -> 底盘速度 -> 积分位姿 -> /odom tf 发布
*/

#include "hero_chassis_controller/hero_chassis_controller.h"

#include <cmath>

#include <pluginlib/class_list_macros.hpp>


namespace hero_chassis_controller {
namespace {

// 把 PID 的输出限制在 ±max 之间
double effortLimit(double effort, double max) {
  if (effort > max) return max;
  if (effort < -max) return -max;
  return effort;
}

}  // namespace

bool HeroChassisController::init(
    hardware_interface::EffortJointInterface* effort_joint_interface,
    ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) {

  setlocale(LC_ALL, "");

  // 1. 获取四个关节句柄
  fl_ = effort_joint_interface->getHandle("left_front_wheel_joint");
  fr_ = effort_joint_interface->getHandle("right_front_wheel_joint");
  bl_ = effort_joint_interface->getHandle("left_back_wheel_joint");
  br_ = effort_joint_interface->getHandle("right_back_wheel_joint");

  // 2. 四个 PID 从 yaml 读
  if (!pid_fl_.init(ros::NodeHandle(controller_nh, "pid_fl"), true)) return false;
  if (!pid_fr_.init(ros::NodeHandle(controller_nh, "pid_fr"), true)) return false;
  if (!pid_bl_.init(ros::NodeHandle(controller_nh, "pid_bl"), true)) return false;
  if (!pid_br_.init(ros::NodeHandle(controller_nh, "pid_br"), true)) return false;

  // target_velocity_ = 5.0;

  // 3. 机构参数和限幅从 yaml 读
  controller_nh.param("wheel_radius", wheel_radius_, wheel_radius_);
  controller_nh.param("wheel_separation_x", wheel_separation_x_, wheel_separation_x_);
  controller_nh.param("wheel_separation_y", wheel_separation_y_, wheel_separation_y_);
  controller_nh.param("max_wheel_velocity", max_wheel_velocity_, max_wheel_velocity_);
  controller_nh.param("cmd_vel_timeout", cmd_vel_timeout_, cmd_vel_timeout_);

  controller_nh.param("max_effort", max_effort_, max_effort_);

  // 模式开关
  controller_nh.param("odom_mode", odom_mode_, false);

  // 4. 订阅速度指令，拿到 /cmd_vel
  cmd_vel_sub_ = root_nh.subscribe("/cmd_vel", 1, &HeroChassisController::cmdVelCallback, this);

  // 5. 里程计发布器 /odom
  odom_pub_ = root_nh.advertise<nav_msgs::Odometry>("odom", 50);
  return true;
}

// 清除 PID 积分历史
void HeroChassisController::starting(const ros::Time& time) {
  pid_fl_.reset();
  pid_fr_.reset();
  pid_bl_.reset();
  pid_br_.reset();
  cmd_vel_ = geometry_msgs::Twist();
  // 重启后从"当前时刻"开始计时，避免第一周期就被判为超时
  last_cmd_time_ = time;

  // 里程计从原点开始
  x_ = 0.0;
  y_ = 0.0;
  yaw_ = 0.0;
}

// 回调函数
void HeroChassisController::cmdVelCallback(const geometry_msgs::Twist& msg) {
  cmd_vel_ = msg;
  last_cmd_time_ = ros::Time::now();
}

  // 速度转换： odom -> base_link
void HeroChassisController::odom2Base(geometry_msgs::Twist& cmd) {
  geometry_msgs::TransformStamped tf_msg;

  try {
    //获取 base_link 相对于 odom 的位置关系
    tf_msg = tf_buffer_.lookupTransform("odom","base_link",ros::Time(0));
  }catch (tf2::TransformException& e) {
    ROS_WARN("查不到 odom->base_link，默认底盘执行：%s",e.what());
    return;
  }

  //
  const geometry_msgs::Quaternion& r = tf_msg.transform.rotation;
  tf2::Quaternion q_odom_from_base(r.x, r.y, r.z, r.w);                 //旋转
  q_odom_from_base.normalize();   // 归一化
  const tf2::Quaternion q_base_from_odom = q_odom_from_base.inverse();  //逆向旋转

  const tf2::Vector3 v_base = tf2::quatRotate(q_base_from_odom, tf2::Vector3(cmd.linear.x, cmd.linear.y, 0.0));

  cmd.linear.x = v_base.x();
  cmd.linear.y = v_base.y();
  //wz 角速度不用转】

}



void HeroChassisController::update(const ros::Time& time, const ros::Duration& period) {
  // 指令超时当作停车
  geometry_msgs::Twist cmd = cmd_vel_;
  if ((time - last_cmd_time_).toSec() > cmd_vel_timeout_) {
    cmd = geometry_msgs::Twist();
  }

  //odom 转换 base_link
  if (odom_mode_) {
    odom2Base(cmd);
  }

  // 逆运动学，算出四个轮子的期望转速
  const double k = (wheel_separation_x_ + wheel_separation_y_) / 2.0;
  const double r = wheel_radius_;


  // 期望转速
  double w_cmd[4];
  w_cmd[0] = (cmd.linear.x - cmd.linear.y - k * cmd.angular.z) / r;  // fl_
  w_cmd[1] = (cmd.linear.x + cmd.linear.y + k * cmd.angular.z) / r;  // fr_
  w_cmd[2] = (cmd.linear.x + cmd.linear.y - k * cmd.angular.z) / r;  // bl_
  w_cmd[3] = (cmd.linear.x - cmd.linear.y + k * cmd.angular.z) / r;  // br_

  // 限幅：有轮子超速就四个轮子一起按比例缩小
  double max_abs = 0.0;
  for (int i = 0; i < 4; ++i) {
    if (std::fabs(w_cmd[i]) > max_abs) {
      max_abs = std::fabs(w_cmd[i]);
    }
  }
  if (max_abs > max_wheel_velocity_) {
    for (int i = 0; i < 4; ++i) {
      w_cmd[i] = w_cmd[i] * max_wheel_velocity_ / max_abs;
    }
  }

  // 读四个轮子的实际转速
  double w_act[4];
  w_act[0] = fl_.getVelocity();
  w_act[1] = fr_.getVelocity();
  w_act[2] = bl_.getVelocity();
  w_act[3] = br_.getVelocity();


  //计算 error = 期望 - 实际
  double effort_fl = pid_fl_.computeCommand(w_cmd[0] - w_act[0], period);
  double effort_fr = pid_fr_.computeCommand(w_cmd[1] - w_act[1], period);
  double effort_bl = pid_bl_.computeCommand(w_cmd[2] - w_act[2], period);
  double effort_br = pid_br_.computeCommand(w_cmd[3] - w_act[3], period);

  fl_.setCommand(effortLimit(effort_fl, max_effort_));
  fr_.setCommand(effortLimit(effort_fr, max_effort_));
  bl_.setCommand(effortLimit(effort_bl, max_effort_));
  br_.setCommand(effortLimit(effort_br, max_effort_));

  // 正运动学，轮速 算 底盘速度
  //与逆运动学公式相反
  const double vx = r / 4.0 * (w_act[0] + w_act[1] + w_act[2] + w_act[3]);
  const double vy = r / 4.0 * (-w_act[0] + w_act[1] + w_act[2] - w_act[3]);
  const double wz = r / (4.0 * k) * (-w_act[0] + w_act[1] - w_act[2] + w_act[3]);

  // 积分成位姿
  // vx vy 是 base_link 下坐标，先转换到 odom
  const double dt = period.toSec();
  x_ += (vx * std::cos(yaw_) - vy * std::sin(yaw_)) * dt;
  y_ += (vx * std::sin(yaw_) + vy * std::cos(yaw_)) * dt;
  yaw_ += wz * dt;

  //发 /odom 和 odom -> base_link
  publishOdometry(time, vx, vy, wz);

}

void HeroChassisController::publishOdometry(const ros::Time &time, double vx, double vy, double wz) {
  // 转换四元数  欧拉角（0,0,yaw），四元数（0,0,sin(yaw/2),cos(yaw/2))
  geometry_msgs::Quaternion q;
  q.x = 0.0;
  q.y = 0.0;
  q.z = std::sin(yaw_ / 2.0);
  q.w = std::cos(yaw_ / 2.0);

  // tf 转换  odom -> base_link
  geometry_msgs::TransformStamped tf_msg;
  tf_msg.header.stamp = time;
  tf_msg.header.frame_id = "odom";
  tf_msg.child_frame_id = "base_link";
  tf_msg.transform.translation.x = x_;
  tf_msg.transform.translation.y = y_;
  tf_msg.transform.translation.z = 0.0;
  tf_msg.transform.rotation = q;
  odom_broadcaster_.sendTransform(tf_msg);

  // odom：位姿 + 速度
  nav_msgs::Odometry odom;
  odom.header.stamp = time;
  odom.header.frame_id = "odom";
  odom.child_frame_id = "base_link";
  odom.pose.pose.position.x = x_;
  odom.pose.pose.position.y = y_;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation = q;

  odom.twist.twist.linear.x = vx;
  odom.twist.twist.linear.y = vy;
  odom.twist.twist.angular.z = wz;
  odom_pub_.publish(odom);
}
}  // namespace hero_chassis_controller

PLUGINLIB_EXPORT_CLASS(hero_chassis_controller::HeroChassisController,
                       controller_interface::ControllerBase)
