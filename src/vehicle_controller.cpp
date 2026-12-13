#include "vehicle_controller.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

VehicleController::VehicleController()
: Node("vehicle_controller")
{
  // All values come from config/parameters.yaml (no defaults in the code).
  wheelbase_ = required_double("wheelbase");
  track_width_ = required_double("track_width");
  kingpin_spacing_ = required_double("kingpin_spacing");
  wheel_radius_ = required_double("wheel_radius");
  max_wheel_angle_ = required_double("max_steering_angle");
  max_velocity_ = required_double("max_velocity");
  timeout_ = required_double("command_timeout");
  const double rate = required_double("publish_rate");

  // The +-25 deg limit applies to each wheel. The inner wheel always turns more
  // than the centre (bicycle) angle, so the centre command is limited to the
  // value at which the inner wheel reaches 25 deg (about 21.9 deg here).
  max_center_angle_ = std::atan(
    wheelbase_ / (wheelbase_ / std::tan(max_wheel_angle_) + kingpin_spacing_ / 2.0));

  start_time_ = now();
  last_velocity_time_ = now();
  last_steering_time_ = now();

  velocity_sub_ = create_subscription<std_msgs::msg::Float64>(
    "/velocity", 10,
    std::bind(&VehicleController::velocity_callback, this, std::placeholders::_1));
  steering_sub_ = create_subscription<std_msgs::msg::Float64>(
    "/steering_angle", 10,
    std::bind(&VehicleController::steering_callback, this, std::placeholders::_1));

  position_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    "/forward_position_controller/commands", 10);
  velocity_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
    "/forward_velocity_controller/commands", 10);

  timer_ = create_wall_timer(
    std::chrono::duration<double>(1.0 / rate),
    std::bind(&VehicleController::timer_callback, this));

  RCLCPP_INFO(
    get_logger(), "L=%.3f T=%.3f T_kp=%.3f r=%.4f | max wheel angle %.1f deg, "
    "max centre angle %.1f deg, max speed %.2f m/s",
    wheelbase_, track_width_, kingpin_spacing_, wheel_radius_,
    max_wheel_angle_ * 180.0 / M_PI, max_center_angle_ * 180.0 / M_PI, max_velocity_);
}

double VehicleController::required_double(const std::string & name)
{
  rcl_interfaces::msg::ParameterDescriptor desc;
  desc.dynamic_typing = true;
  declare_parameter(name, rclcpp::ParameterValue{}, desc);
  const auto p = get_parameter(name);
  switch (p.get_type()) {
    case rclcpp::ParameterType::PARAMETER_DOUBLE:
      return p.as_double();
    case rclcpp::ParameterType::PARAMETER_INTEGER:
      return static_cast<double>(p.as_int());
    default:
      throw std::runtime_error(
              "Parameter '" + name + "' is missing: set it in config/parameters.yaml");
  }
}

std::pair<double, double> VehicleController::ackermann_steering_angles(double delta) const
{
  if (std::abs(delta) < 1e-4) {
    return {0.0, 0.0};
  }
  // Turning radius of the rear-axle centre; positive delta = left turn.
  const double R = wheelbase_ / std::tan(std::abs(delta));
  const double inner = std::atan(wheelbase_ / (R - kingpin_spacing_ / 2.0));
  const double outer = std::atan(wheelbase_ / (R + kingpin_spacing_ / 2.0));
  if (delta > 0.0) {
    return {inner, outer};     // left wheel is inner
  }
  return {-outer, -inner};     // right wheel is inner
}

std::pair<double, double> VehicleController::rear_wheel_speeds(double v, double delta) const
{
  double left = v;
  double right = v;
  if (std::abs(delta) >= 1e-4) {
    const double R = wheelbase_ / std::tan(std::abs(delta));
    const double omega = v / R;
    const double inner = omega * (R - track_width_ / 2.0);
    const double outer = omega * (R + track_width_ / 2.0);
    if (delta > 0.0) {
      left = inner;
      right = outer;
    } else {
      left = outer;
      right = inner;
    }
    // Keep the faster wheel within the motor limit, preserving the ratio.
    const double peak = std::max(std::abs(left), std::abs(right));
    if (peak > max_velocity_) {
      left *= max_velocity_ / peak;
      right *= max_velocity_ / peak;
    }
  }
  return {left / wheel_radius_, right / wheel_radius_};
}

void VehicleController::velocity_callback(const std_msgs::msg::Float64::SharedPtr msg)
{
  velocity_ = std::clamp(msg->data, -max_velocity_, max_velocity_);
  if (!got_command_) {
    got_command_ = true;
    RCLCPP_INFO(get_logger(), "Receiving commands on /velocity and /steering_angle.");
  }
  last_velocity_time_ = now();
}

void VehicleController::steering_callback(const std_msgs::msg::Float64::SharedPtr msg)
{
  steering_ = std::clamp(msg->data, -max_center_angle_, max_center_angle_);
  last_steering_time_ = now();
}

void VehicleController::timer_callback()
{
  const auto t = now();

  // Diagnostics: the ros2_control forward controllers subscribe to these topics.
  // (Skipped for the first 15 s while Gazebo starts and the controllers are spawned.)
  if ((t - start_time_).seconds() > 15.0 &&
    (position_pub_->get_subscription_count() == 0 ||
    velocity_pub_->get_subscription_count() == 0))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "ros2_control controllers are not running (no subscriber on /forward_*_controller/commands). "
      "Check: ros2 control list_controllers  (all three must be 'active').");
  }
  // Safety: stop / straighten if commands stop arriving.
  if ((t - last_velocity_time_).seconds() > timeout_) {
    velocity_ = 0.0;
  }
  if ((t - last_steering_time_).seconds() > timeout_) {
    steering_ = 0.0;
  }

  const auto angles = ackermann_steering_angles(steering_);
  const auto speeds = rear_wheel_speeds(velocity_, steering_);

  std_msgs::msg::Float64MultiArray pos;
  pos.data = {angles.first, angles.second};
  position_pub_->publish(pos);

  std_msgs::msg::Float64MultiArray vel;
  vel.data = {speeds.first, speeds.second};
  velocity_pub_->publish(vel);
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VehicleController>());
  rclcpp::shutdown();
  return 0;
}
