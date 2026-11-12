#pragma once

#include <control_toolbox/pid.h>
#include <controller_interface/controller.h>
#include <geometry_msgs/Twist.h>
#include <hardware_interface/joint_command_interface.h>
#include <ros/ros.h>
#include <nav_msgs/Odometry.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace hero_chassis_controller {

class HeroChassisController
    : public controller_interface::Controller<hardware_interface::EffortJointInterface> {
 public:
  bool init(hardware_interface::EffortJointInterface* effort_joint_interface,
            ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh) override;

  // 控制器启动时，清除 PID 积分历史
  void starting(const ros::Time& time) override;
  void update(const ros::Time& time, const ros::Duration& period) override;

 private:
  // /cmd_vel 的回调，负责存指令
  void cmdVelCallback(const geometry_msgs::Twist& msg);

  //把位姿发送 /odom ，并广播 odom -> base_link 的 tf
  void publishOdometry(const ros::Time& time,double vx,double vy,double wz);

  // odom 转换成 base_link
  void odom2Base(geometry_msgs::Twist& cmd);


  hardware_interface::JointHandle fl_, fr_, bl_, br_;       // 四个轮子
  control_toolbox::Pid pid_fl_, pid_fr_, pid_bl_, pid_br_;  // 四个 PID
  // double target_velocity_ = 5.0;  // 目标速度（废弃,改为 /cmd_vel ）

  // 速度指令 + 收到时间（判断指令过时）
  geometry_msgs::Twist cmd_vel_;
  ros::Subscriber cmd_vel_sub_;
  ros::Time last_cmd_time_;

  double wheel_radius_ = 0.07625;
  double wheel_separation_x_ = 0.4;
  double wheel_separation_y_ = 0.4;
  double max_wheel_velocity_ = 50;  // 关节限速
  double cmd_vel_timeout_ = 0.5;    // 超时清零

  double max_effort_ = 5.0;  // 力矩上限

    //里程计位姿
    double x_ = 0.0;
    double y_ = 0.0;
    double yaw_ = 0.0;
    ros::Publisher odom_pub_;
    tf2_ros::TransformBroadcaster odom_broadcaster_;

    bool odom_mode_ = false;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener tf_listener_{tf_buffer_};
};

}  // namespace hero_chassis_controller
