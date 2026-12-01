// -*- mode: c++ -*-

#pragma once

#include <aerial_robot_control/flight_navigation.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <geometry_msgs/QuaternionStamped.h>
#include <spinal/DesireCoord.h>
#include <aerial_robot_msgs/SimpleFlightNav.h>

namespace aerial_robot_navigation
{
class GimbalrotorNavigator : public BaseNavigator
{
public:
  GimbalrotorNavigator();
  ~GimbalrotorNavigator()
  {
  }

  void initialize(ros::NodeHandle nh, ros::NodeHandle nhp,
                  boost::shared_ptr<aerial_robot_model::RobotModel> robot_model,
                  boost::shared_ptr<aerial_robot_estimation::StateEstimator> estimator, double loop_du) override;

  void update() override;

private:
  ros::Publisher target_baselink_rpy_pub_;
  ros::Subscriber final_target_baselink_rot_sub_, final_target_baselink_rpy_sub_;
  ros::Subscriber simple_navi_sub_;
  ros::Subscriber body_rot_delta_sub_, body_rot_delta_quat_sub_;

  void baselinkRotationProcess();
  void rosParamInit() override;
  void targetBaselinkRotCallback(const geometry_msgs::QuaternionStampedConstPtr& msg);
  void targetBaselinkRPYCallback(const geometry_msgs::Vector3StampedConstPtr& msg);
  void bodyRotDeltaCallback(const geometry_msgs::Vector3StampedConstPtr& msg);
  void bodyRotDeltaQuatCallback(const geometry_msgs::QuaternionStampedConstPtr& msg);
  void applyBodyRotDelta(const tf::Quaternion& delta_q);
  void naviCallback(const aerial_robot_msgs::FlightNavConstPtr& msg) override;
  void simpleNaviCallback(const aerial_robot_msgs::SimpleFlightNav::ConstPtr& msg);

  void reset() override;

  /* target baselink rotation */
  double prev_rotation_stamp_;
  tf::Quaternion curr_target_baselink_rot_, final_target_baselink_rot_;
  bool eq_cog_world_;

  /* rosparam */
  double baselink_rot_change_thresh_;
  double baselink_rot_pub_interval_;
  double body_rot_roll_limit_;
  double body_rot_pitch_limit_;
};
};  // namespace aerial_robot_navigation
