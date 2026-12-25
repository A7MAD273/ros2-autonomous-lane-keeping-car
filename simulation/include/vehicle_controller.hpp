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

  using Subscription = rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr;
  Subscription fault_subscription(const std::string & name, double & value);
  double faulty_speed(double asked, double dt);
  double faulty_steering(double asked, double dt);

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

  // Simulated faults of the car (switches in the task panel). 0 = perfect car; nothing
  // publishes them on the real car, so there they stay 0.
  double servo_offset_{0.0};    // wheels turned this much more than asked [rad]
  double steering_ratio_{0.0};  // every angle bigger by this fraction (-0.2 = 20 % smaller)
  double steering_play_{0.0};   // free movement in the linkage, left stop to right stop [rad]
  double weak_servo_{0.0};      // the servo is this fraction slower and stops short
  double weak_battery_{0.0};    // the motors are this fraction slower and pull this much less
  double wheel_mismatch_{0.0};  // > 0: right rear wheel smaller by this fraction, < 0: left one
  // ... how strong they are (parameters.yaml: disturbance_*)
  double servo_lag_;
  double servo_rate_;
  double servo_reach_loss_;
  double motor_accel_;
  // ... and where the faulty parts stand now
  double servo_angle_{0.0};
  double linkage_angle_{0.0};
  double motor_speed_{0.0};

  rclcpp::Time last_time_;
  rclcpp::Time start_time_;
  rclcpp::Time last_velocity_time_;
  rclcpp::Time last_steering_time_;

  Subscription velocity_sub_;
  Subscription steering_sub_;
  std::vector<Subscription> fault_subs_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr position_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

#endif  // AMR_ACKERMANN_SIM__VEHICLE_CONTROLLER_HPP_
