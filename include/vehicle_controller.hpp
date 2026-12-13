#ifndef AMR_ACKERMANN_SIM__VEHICLE_CONTROLLER_HPP_
#define AMR_ACKERMANN_SIM__VEHICLE_CONTROLLER_HPP_

#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

/**
 * Converts a bicycle-model command (rear-axle speed v [m/s], virtual centre
 * steering angle delta [rad]) into per-joint commands:
 *  - left/right front steering angles from ideal Ackermann geometry, computed
 *    about the king-pins (spacing T_kp);
 *  - left/right rear wheel angular velocities (electronic differential, track T).
 */
class VehicleController : public rclcpp::Node
{
public:
  VehicleController();

private:
  double required_double(const std::string & name);
  std::pair<double, double> ackermann_steering_angles(double delta) const;
  std::pair<double, double> rear_wheel_speeds(double v, double delta) const;

  void velocity_callback(const std_msgs::msg::Float64::SharedPtr msg);
  void steering_callback(const std_msgs::msg::Float64::SharedPtr msg);
  void timer_callback();

  // Parameters
  double wheelbase_;
  double track_width_;
  double kingpin_spacing_;
  double wheel_radius_;
  double max_wheel_angle_;
  double max_velocity_;
  double timeout_;
  double max_center_angle_;  // centre angle at which the inner wheel reaches max_wheel_angle_

  // Latest commands
  double velocity_{0.0};
  double steering_{0.0};
  bool got_command_{false};
  rclcpp::Time start_time_;
  rclcpp::Time last_velocity_time_;
  rclcpp::Time last_steering_time_;

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr velocity_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr steering_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr position_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#endif  // AMR_ACKERMANN_SIM__VEHICLE_CONTROLLER_HPP_
