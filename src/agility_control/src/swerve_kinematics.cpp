// Swerve drive inverse kinematics: /cmd_vel -> steering angles and wheel
// speeds for steering_controller and wheel_controller.
//
// Each wheel at (x_i, y_i) from the base center must move with
//     v_i = (vx - wz * y_i,  vy + wz * x_i)
// so its steering angle is atan2(v_iy, v_ix) and its rolling speed is
// |v_i| / wheel_radius. Steering is limited to +/- pi/2, so an angle outside
// that range is flipped by pi and the wheel spins backwards. Without a
// recent command the wheels stop and keep their angle.
//
// The commanded twist is rate limited first: the center of mass sits
// ~0.53 m high and ~0.16 m behind the front axle, so braking harder than
// ~3 m/s^2 tips the robot forward.
//
// C++ on purpose: it runs on simulation time, and rclpy spends ~30% of a
// CPU core just processing /clock (one message per physics step).

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace
{

struct Wheel
{
  double x;
  double y;
  double angle{0.0};
};

}  // namespace

class SwerveKinematics : public rclcpp::Node
{
public:
  SwerveKinematics()
  : Node("swerve_kinematics")
  {
    // Defaults from swerve_description/config/chassis_version_6.0.yaml
    radius_ = declare_parameter("wheel_radius", 0.075);
    const double half_base = declare_parameter("wheelbase", 0.42) / 2.0;
    const double half_track = declare_parameter("track_width", 0.547) / 2.0;
    limit_ = declare_parameter("steering_limit", M_PI / 2.0);
    timeout_ = declare_parameter("cmd_timeout", 0.5);
    const double rate = declare_parameter("rate", 50.0);
    // Well below the ~3 m/s^2 tipping limit
    max_linear_accel_ = declare_parameter("max_linear_accel", 1.0);
    max_angular_accel_ = declare_parameter("max_angular_accel", 2.0);

    // Command order shared with controllers.yaml: fl, fr, bl, br
    wheels_ = {{
      {half_base, half_track},
      {half_base, -half_track},
      {-half_base, half_track},
      {-half_base, -half_track},
    }};

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10,
      [this](geometry_msgs::msg::Twist::ConstSharedPtr msg) {
        cmd_ = *msg;
        last_cmd_time_ = now();
      });

    steering_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "steering_controller/commands", 10);
    wheel_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      "wheel_controller/commands", 10);

    // Follows the node clock, i.e. simulation time with use_sim_time
    timer_ = rclcpp::create_timer(
      this, get_clock(), rclcpp::Duration::from_seconds(1.0 / rate),
      [this]() {update();});

    RCLCPP_INFO(
      get_logger(),
      "radius %.3f m, wheelbase %.3f m, track %.3f m, max accel %.2f m/s^2 "
      "%.2f rad/s^2", radius_, 2 * half_base, 2 * half_track,
      max_linear_accel_, max_angular_accel_);
  }

private:
  bool active()
  {
    return last_cmd_time_ &&
           (now() - *last_cmd_time_).seconds() < timeout_;
  }

  // Move the sent twist toward the target within the acceleration limits
  void limit_rate(double target_vx, double target_vy, double target_wz)
  {
    const rclcpp::Time stamp = now();

    if (!last_update_) {
      last_update_ = stamp;
      return;
    }

    const double dt = (stamp - *last_update_).seconds();
    last_update_ = stamp;

    // Simulation paused (time frozen): keep the current twist
    if (dt <= 0.0) {
      return;
    }

    // Linear change limited as a vector, so turning the direction of travel
    // (e.g. forward to sideways) is bounded too
    double dvx = target_vx - vx_;
    double dvy = target_vy - vy_;
    const double change = std::hypot(dvx, dvy);
    const double max_change = max_linear_accel_ * dt;

    if (change > max_change) {
      dvx *= max_change / change;
      dvy *= max_change / change;
    }

    vx_ += dvx;
    vy_ += dvy;

    const double max_turn = max_angular_accel_ * dt;
    wz_ += std::clamp(target_wz - wz_, -max_turn, max_turn);
  }

  // Steering angle and wheel speed (rad/s) for one wheel
  std::pair<double, double> wheel_command(const Wheel & wheel) const
  {
    const double wheel_vx = vx_ - wz_ * wheel.y;
    const double wheel_vy = vy_ + wz_ * wheel.x;
    double speed = std::hypot(wheel_vx, wheel_vy);

    // Nearly stopped: keep the angle instead of snapping to 0
    if (speed < 1e-4) {
      return {wheel.angle, 0.0};
    }

    double angle = std::atan2(wheel_vy, wheel_vx);

    // Fold into the steering range by reversing the wheel
    if (angle > limit_) {
      angle -= M_PI;
      speed = -speed;
    } else if (angle < -limit_) {
      angle += M_PI;
      speed = -speed;
    }

    return {angle, speed / radius_};
  }

  void update()
  {
    if (active()) {
      limit_rate(cmd_.linear.x, cmd_.linear.y, cmd_.angular.z);
    } else {
      limit_rate(0.0, 0.0, 0.0);
    }

    std_msgs::msg::Float64MultiArray steering;
    std_msgs::msg::Float64MultiArray speeds;

    for (auto & wheel : wheels_) {
      const auto [angle, speed] = wheel_command(wheel);
      wheel.angle = angle;
      steering.data.push_back(angle);
      speeds.data.push_back(speed);
    }

    steering_pub_->publish(steering);
    wheel_pub_->publish(speeds);
  }

  double radius_;
  double limit_;
  double timeout_;
  double max_linear_accel_;
  double max_angular_accel_;

  std::array<Wheel, 4> wheels_;

  geometry_msgs::msg::Twist cmd_;
  std::optional<rclcpp::Time> last_cmd_time_;
  std::optional<rclcpp::Time> last_update_;

  // Rate-limited twist actually sent to the wheels
  double vx_{0.0};
  double vy_{0.0};
  double wz_{0.0};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steering_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SwerveKinematics>());
  rclcpp::shutdown();
  return 0;
}
