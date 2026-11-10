#pragma once

#include <ros/ros.h>
#include <controller_interface/controller.h>
#include <hardware_interface/joint_command_interface.h>
#include <control_toolbox/pid.h>

namespace hero_chassis_controller {
    class HeroChassisController :
    public
    controller_interface::Controller<hardware_interface::EffortJointInterface> {
    public:
        bool init(hardware_interface::EffortJointInterface*
            effort_joint_interface,
            ros::NodeHandle& nh,
            ros::NodeHandle& controller_nh
            );

        void update(const ros::Time& time,const ros::Duration& period) override;

    private:
        hardware_interface::JointHandle fl_, fr_, bl_, br;          // four wheels
        control_toolbox::Pid pid_fl_, pid_fr_, pid_bl_, pid_br_;    // four PIDs of wheels
        double target_velocity_;  //  target v
    };
}

