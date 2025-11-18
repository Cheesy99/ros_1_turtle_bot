#ifndef TURTLEBOT3_DIFF_DRIVE_CONTROL_H__
#define TURTLEBOT3_DIFF_DRIVE_CONTROL_H__

#include <ros/ros.h>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <nav_msgs/Odometry.h>



namespace turtlebot3
{
class DiffDriveControl
{
public:
  explicit DiffDriveControl(ros::NodeHandle& nh);

  /**
   * @brief Resets controller to initial state
   */
  void reset();

  /**
   * @brief Sets new target goal and activates controller.
   * @param goal New target goal
   */
  void setGoalPose(const geometry_msgs::Pose& goal);

  /**
   * @brief Stops and resets the controller.
   */
  void stop();

  /**
   * @brief Retrieves if currently a target goal is set and the controller is active.
   * @return true, when controller is active
   */
  bool isActive() const;

  /**
   * @brief Computes appropriate twist message in order to reach the goal pose.
   * @param time_diff Time since last call
   * @param robot_pose Current robot pose
   * @param odom Current robot odometry
   * @return Twist message to execute
   */
  geometry_msgs::Twist computeTwist(const ros::Duration& time_diff, const geometry_msgs::Pose& robot_pose, const nav_msgs::Odometry& odom);

protected:
  /// | ------ Additional Methods ------ |
  /// v                                  v

  // parameters
  double max_linear_vel_;  
  double max_linear_acc_;
  double max_angular_vel_;
  double max_angular_acc_;

  double pos_tolerance_;
  double angular_tolerance_;

  double old_linear_x_velocity_;
  double old_angular_z_velocity_;

  bool allow_backward_;

  double p_gain_;

  bool is_active_;
  bool first_heading_alignment_done_;
  bool goal_position_reached_;

  geometry_msgs::Pose goal_pose_;
};
}

#endif
