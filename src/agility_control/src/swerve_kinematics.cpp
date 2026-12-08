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
// Each wheel speed is scaled by cos(steering error), measured from
// /joint_states: a wheel only pushes once it points where it should, so
// changing the direction of travel (e.g. forward to sideways) does not twist
// the base while the steering turns.
//
// The commanded twist is rate limited first: the center of mass sits
// ~0.53 m high and ~0.16 m behind the front axle, so braking harder than
// ~3 m/s^2 tips the robot forward.
//
// Wheel odometry (forward kinematics) from /joint_states: each wheel moves
// the ground at r * w_i along its steering angle; the body twist is the
// least-squares fit over the four wheels (closed form, the wheels are
// symmetric about the center):
//     vx = mean(v_ix)   vy = mean(v_iy)
//     wz = sum(x_i v_iy - y_i v_ix) / sum(x_i^2 + y_i^2)
// integrated into /odom and the TF odom -> base_link. Like a real robot it
// drifts: wheel scrub while turning in place shows up as yaw error.
//
// C++ on purpose: it runs on simulation time, and rclpy spends ~30% of a
// CPU core just processing /clock (one message per physics step).

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "tf2_ros/transform_broadcaster.h"

namespace
{

struct Wheel
{
  std::string name;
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
      {"fl", half_base, half_track},
      {"fr", half_base, -half_track},
      {"bl", -half_base, half_track},
      {"br", -half_base, -half_track},
    }};

    // Wheel odometry
    odom_frame_ = declare_parameter("odom_frame", std::string("odom"));
    base_frame_ = declare_parameter("base_frame", std::string("base_link"));
    publish_tf_ = declare_parameter("publish_tf", true);

    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
      "joint_states", 10,
      [this](sensor_msgs::msg::JointState::ConstSharedPtr msg) {
        update_odometry(*msg);
      });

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
      auto [angle, speed] = wheel_command(wheel);
      wheel.angle = angle;

      // Wait for the steering: no push while misaligned
      const auto measured = steering_angles_.find(wheel.name);
      if (measured != steering_angles_.end()) {
        speed *= std::max(0.0, std::cos(angle - measured->second));
      }

      steering.data.push_back(angle);
      speeds.data.push_back(speed);
    }

    steering_pub_->publish(steering);
    wheel_pub_->publish(speeds);
  }

  // Integrate the wheel odometry from one joint state message
  void update_odometry(const sensor_msgs::msg::JointState & msg)
  {
    std::unordered_map<std::string, std::pair<double, double>> state;

    for (size_t i = 0; i < msg.name.size(); ++i) {
      const double position = i < msg.position.size() ? msg.position[i] : 0.0;
      const double velocity = i < msg.velocity.size() ? msg.velocity[i] : 0.0;
      state[msg.name[i]] = {position, velocity};
    }

    // Ground velocity of each wheel and least-squares body twist
    double sum_vx = 0.0, sum_vy = 0.0, sum_moment = 0.0, sum_r2 = 0.0;

    for (const auto & wheel : wheels_) {
      const auto steering = state.find(wheel.name + "_steering_joint");
      const auto spin = state.find(wheel.name + "_wheel_joint");

      if (steering == state.end() || spin == state.end()) {
        return;   // not every joint in this message
      }

      steering_angles_[wheel.name] = steering->second.first;

      const double speed = radius_ * spin->second.second;
      const double wheel_vx = speed * std::cos(steering->second.first);
      const double wheel_vy = speed * std::sin(steering->second.first);

      sum_vx += wheel_vx;
      sum_vy += wheel_vy;
      sum_moment += wheel.x * wheel_vy - wheel.y * wheel_vx;
      sum_r2 += wheel.x * wheel.x + wheel.y * wheel.y;
    }

    const double vx = sum_vx / wheels_.size();
    const double vy = sum_vy / wheels_.size();
    const double wz = sum_moment / sum_r2;

    const rclcpp::Time stamp(msg.header.stamp, RCL_ROS_TIME);

    if (last_odom_time_) {
      const double dt = (stamp - *last_odom_time_).seconds();

      if (dt <= 0.0) {
        return;   // paused or repeated stamp
      }

      // Midpoint integration in the odom frame
      const double heading = yaw_ + 0.5 * wz * dt;
      x_ += (vx * std::cos(heading) - vy * std::sin(heading)) * dt;
      y_ += (vx * std::sin(heading) + vy * std::cos(heading)) * dt;
      yaw_ = std::atan2(std::sin(yaw_ + wz * dt), std::cos(yaw_ + wz * dt));
    }

    last_odom_time_ = stamp;

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg.header.stamp;
    odom.header.frame_id = odom_frame_;
    odom.child_frame_id = base_frame_;
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.orientation.z = std::sin(yaw_ / 2.0);
    odom.pose.pose.orientation.w = std::cos(yaw_ / 2.0);
    odom.twist.twist.linear.x = vx;
    odom.twist.twist.linear.y = vy;
    odom.twist.twist.angular.z = wz;

    // Planar odometry: z, roll and pitch are not observed
    for (const int i : {0, 7}) {   // x, y
      odom.pose.covariance[i] = 1e-3;
      odom.twist.covariance[i] = 1e-3;
    }
    for (const int i : {14, 21, 28}) {   // z, roll, pitch
      odom.pose.covariance[i] = 1e6;
      odom.twist.covariance[i] = 1e6;
    }
    odom.pose.covariance[35] = 1e-2;    // yaw (turn-in-place scrub)
    odom.twist.covariance[35] = 1e-2;

    odom_pub_->publish(odom);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = base_frame_;
      transform.transform.translation.x = x_;
      transform.transform.translation.y = y_;
      transform.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }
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

  // Wheel odometry
  std::string odom_frame_;
  std::string base_frame_;
  bool publish_tf_;
  double x_{0.0};
  double y_{0.0};
  double yaw_{0.0};
  std::optional<rclcpp::Time> last_odom_time_;

  // Measured steering angle of each wheel (from /joint_states)
  std::unordered_map<std::string, double> steering_angles_;

  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SwerveKinematics>());
  rclcpp::shutdown();
  return 0;
}
