// Copyright 2022 Pixel Robotics.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

/*
 * Author: Tony Najjar
 */

#define _USE_MATH_DEFINES

#include <algorithm>
#include <cmath>
#include <memory>
#include <queue>
#include <string>
#include <utility>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/logging.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tricycle_controller/tricycle_controller.hpp"

namespace
{
constexpr auto DEFAULT_COMMAND_TOPIC = "~/cmd_vel";
constexpr auto DEFAULT_ACKERMANN_OUT_TOPIC = "~/cmd_ackermann";
constexpr auto DEFAULT_ODOMETRY_TOPIC = "~/odom";
constexpr auto DEFAULT_TRANSFORM_TOPIC = "/tf";
constexpr auto DEFAULT_RESET_ODOM_SERVICE = "~/reset_odometry";
constexpr auto DEFAULT_SET_EXACT_MODE_SERVICE = "~/set_exact_mode";
constexpr auto DEFAULT_SET_STEERING_SERVICE = "~/set_steering";
constexpr auto DEFAULT_CHURN_ACTIVE_TOPIC = "~/steering_churn_active";
constexpr auto DEFAULT_CHURN_EVENT_TOPIC = "~/steering_churn";
}  // namespace

namespace tricycle_controller
{
using namespace std::chrono_literals;
using controller_interface::interface_configuration_type;
using controller_interface::InterfaceConfiguration;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using lifecycle_msgs::msg::State;

TricycleController::TricycleController() : controller_interface::ControllerInterface() {}

CallbackReturn TricycleController::on_init()
{
  try
  {
    // Create the parameter listener and get the parameters
    param_listener_ = std::make_shared<ParamListener>(get_node());
    params_ = param_listener_->get_params();
  }
  catch (const std::exception & e)
  {
    fprintf(stderr, "Exception thrown during init stage with message: %s \n", e.what());
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration TricycleController::command_interface_configuration() const
{
  InterfaceConfiguration command_interfaces_config;
  command_interfaces_config.type = interface_configuration_type::INDIVIDUAL;
  command_interfaces_config.names.push_back(params_.traction_joint_name + "/" + HW_IF_VELOCITY);
  command_interfaces_config.names.push_back(params_.steering_joint_name + "/" + HW_IF_POSITION);
  return command_interfaces_config;
}

InterfaceConfiguration TricycleController::state_interface_configuration() const
{
  InterfaceConfiguration state_interfaces_config;
  state_interfaces_config.type = interface_configuration_type::INDIVIDUAL;
  state_interfaces_config.names.push_back(params_.traction_joint_name + "/" + HW_IF_VELOCITY);
  state_interfaces_config.names.push_back(params_.steering_joint_name + "/" + HW_IF_POSITION);
  return state_interfaces_config;
}

void TricycleController::clip_speed_for_angle(
  double & wheel_speed,
  double steering_angle)
{
  const auto & speed_limits = params_.clipping.speed_limits;
  const auto & angle_limits = params_.clipping.angle_limits;
  double speed_scale         = 0.1;
  double speed_offset_factor = 0.98;
  double min_speed = 0.0, max_speed = 0.0;

  for (size_t i = 0; i < angle_limits.size(); ++i) {
    if (angle_limits[i] >= std::abs(steering_angle)) {
      if (speed_limits[i] < min_speed) {
        min_speed = speed_limits[i] + speed_scale;
      }
      if (i+1 < speed_limits.size() && speed_limits[i+1] > max_speed) {
        max_speed = speed_limits[i+1]*speed_offset_factor - speed_scale;
      }
    }
  }
  wheel_speed = std::clamp(wheel_speed, min_speed, max_speed);
}

void TricycleController::clip_angle_for_speed(
  double & steering_angle,
  double   wheel_speed)
{
  const auto & speed_limits = params_.clipping.speed_limits;
  const auto & angle_limits = params_.clipping.angle_limits;
  auto loc = std::lower_bound(speed_limits.begin(),
                              speed_limits.end(),
                              std::abs(wheel_speed));
  int idx = int(loc - speed_limits.begin()) - 1;
  idx = std::clamp(idx, 0, int(angle_limits.size()) - 1);

  double angle_limit = angle_limits[idx];
  steering_angle = std::clamp(steering_angle, -angle_limit, angle_limit);
}

void TricycleController::clip_wheel_speed_and_steering_angle(
  double & wheel_speed, double & steering_angle)
{
  clip_speed_for_angle(wheel_speed, steering_angle);
  clip_angle_for_speed(steering_angle, wheel_speed);
}

controller_interface::return_type TricycleController::update(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  // if the mutex is unable to lock, last_command_msg_ won't be updated
  received_velocity_msg_ptr_.try_get([this](const std::shared_ptr<TwistStamped> & msg)
                                     { last_command_msg_ = msg; });
  if (last_command_msg_ == nullptr)
  {
    RCLCPP_WARN(get_node()->get_logger(), "Velocity message received was a nullptr.");
    return controller_interface::return_type::ERROR;
  }

  const auto age_of_last_command = time - last_command_msg_->header.stamp;
  // Brake if cmd_vel has timeout, override the stored command
  if (age_of_last_command > cmd_vel_timeout_)
  {
    last_command_msg_->twist.linear.x = 0.0;
    last_command_msg_->twist.angular.z = 0.0;
  }

  // command may be limited further by Limiters,
  // without affecting the stored twist command
  TwistStamped command = *last_command_msg_;
  double & linear_command = command.twist.linear.x;
  double & angular_command = command.twist.angular.z;
  double Ws_read = traction_joint_[0].velocity_state.get().get_value();     // in radians/s
  double alpha_read = steering_joint_[0].position_state.get().get_value();  // in radians

  tf2::Quaternion orientation;
  orientation.setRPY(0.0, 0.0, odometry_.getHeading());

  if (realtime_odometry_publisher_->trylock())
  {
    auto & odometry_message = realtime_odometry_publisher_->msg_;
    odometry_message.header.stamp = time;
    if (!params_.odom_only_twist)
    {
      odometry_message.pose.pose.position.x = odometry_.getX();
      odometry_message.pose.pose.position.y = odometry_.getY();
      odometry_message.pose.pose.orientation.x = orientation.x();
      odometry_message.pose.pose.orientation.y = orientation.y();
      odometry_message.pose.pose.orientation.z = orientation.z();
      odometry_message.pose.pose.orientation.w = orientation.w();
    }
    odometry_message.twist.twist.linear.x = odometry_.getLinear();
    // Lateral motion of base_link about the pivot point (pivot_offset); 0 by default.
    odometry_message.twist.twist.linear.y = odometry_.getLinearY();
    odometry_message.twist.twist.angular.z = odometry_.getAngular();
    realtime_odometry_publisher_->unlockAndPublish();
  }

  if (params_.enable_odom_tf && realtime_odometry_transform_publisher_->trylock())
  {
    auto & transform = realtime_odometry_transform_publisher_->msg_.transforms.front();
    transform.header.stamp = time;
    transform.transform.translation.x = odometry_.getX();
    transform.transform.translation.y = odometry_.getY();
    transform.transform.rotation.x = orientation.x();
    transform.transform.rotation.y = orientation.y();
    transform.transform.rotation.z = orientation.z();
    transform.transform.rotation.w = orientation.w();
    realtime_odometry_transform_publisher_->unlockAndPublish();
  }

  // Compute wheel velocity and angle
  auto [alpha_write, Ws_write] = twist_to_ackermann(linear_command, angular_command);

  // keep_wheel_side (exact mode): a turn on the spot with the wheel on the other
  // side than the spin rule's stays there and reverses traction instead.
  if (use_exact_mode_ && keep_wheel_side_ && linear_command == 0.0 && angular_command != 0.0 &&
      !previous_commands_.empty())
  {
    constexpr double kMinSideAngle = 0.1;  // rad
    const double side_angle = previous_commands_.back().steering_angle;
    if (std::abs(side_angle) >= kMinSideAngle && std::signbit(side_angle) != std::signbit(alpha_write))
    {
      alpha_write = -alpha_write;
      Ws_write = -Ws_write;
    }
  }

  // The spin rule in twist_to_ackermann maps (v == 0, w != 0) to +-90 deg no
  // matter how small |w| is. Upstream produces such twists transiently when a
  // drive is brought to a standstill (TEB's turning-on-spot state, the
  // velocity smoother's linear deadband) and the resulting +-90 deg jump is
  // not evidence of steering churn: counting it started a churn episode on
  // every stop and froze the wheel for the steady demand that followed.
  const bool spin_rule_demand = linear_command == 0.0 && angular_command != 0.0;

  // A twist that is (almost) zero carries no motion: keep the wheel where it is
  // instead of turning it to the +-90 deg the spin rule would produce.
  const bool steering_held =
    apply_steering_hold(linear_command, angular_command, time.seconds(), alpha_write, Ws_write);
  // With zero_hold_time the re-centre after the hold needs a full hold time of
  // standstill commands, so it cannot churn the wheel either.
  const bool held_zero_recentre = params_.steering_hold.zero_hold_time > 0.0 &&
    linear_command == 0.0 && angular_command == 0.0;

  // set_steering: a standing robot turns its wheel to the requested angle (no
  // traction); the first command that carries motion releases the target.
  bool steering_targeted = false;
  if (steering_target_active_)
  {
    const bool standstill_command =
      std::abs(linear_command) < params_.steering_hold.linear_threshold &&
      std::abs(angular_command) < params_.steering_hold.angular_threshold;
    if (standstill_command)
    {
      alpha_write = steering_target_;
      Ws_write = 0.0;
      steering_targeted = true;
    }
    else
    {
      steering_target_active_ = false;
    }
  }
  const bool churn_evidence =
    !spin_rule_demand && !steering_held && !held_zero_recentre && !steering_targeted;

  // When steering angle slightly exceeds max turning rate at high speed, it should be capped to steering_angle_limit_high_speed
  if (Ws_write >= params_.high_speed_threshold &&
      std::abs(alpha_write) > params_.steering_angle_limit_high_speed  &&
      std::abs(alpha_write) < params_.steering_angle_limit_high_speed + params_.high_speed_steering_limit_threshold)
  {
    alpha_write = std::clamp(
      alpha_write,
      -params_.steering_angle_limit_high_speed ,
       params_.steering_angle_limit_high_speed );
  }

  // When steering angle slightly exceeds max turning rate during tur at high speed, it should be capped to steering_angle_turning_limit_high_speed
  if (Ws_write >= params_.high_speed_turning_threshold &&
      std::abs(alpha_write) > params_.steering_angle_turning_limit_high_speed  &&
      std::abs(alpha_write) < params_.steering_angle_turning_limit_high_speed + params_.high_speed_turning_steering_limit_threshold)
  {
    alpha_write = std::clamp(
      alpha_write,
      -params_.steering_angle_turning_limit_high_speed ,
       params_.steering_angle_turning_limit_high_speed );
  }

  // Clip
  if (params_.use_clipping && (std::abs(Ws_write) > 1e-6 || std::abs(alpha_write) > 1e-6))
  {
    clip_wheel_speed_and_steering_angle(Ws_write, alpha_write);
  }

  // Use measured linear speed and angular speed from odometry (previous cycle)
  // to decide whether the robot stands still.
  const double current_linear_speed = std::abs(odometry_.getLinear());
  const double current_angular_speed = std::abs(odometry_.getAngular());
  const bool stationary =
    current_linear_speed < low_speed_threshold_ && current_angular_speed < low_speed_threshold_;

  // Stationary steering churn: detect demands that only churn the steering
  // wheel while the robot does not move, and filter them aggressively.
  bool churn_filter_active = false;
  bool churn_debouncing = false;
  if (params_.steering_churn.enabled)
  {
    update_churn_monitor(alpha_write, stationary, churn_evidence, time.seconds());
    churn_filter_active = churn_active_ && stationary;
    if (churn_filter_active)
    {
      bool settled = false;
      alpha_write = churn_filter(
        alpha_write, time.seconds(), previous_commands_.back().steering_angle, settled);
      churn_debouncing = !settled;
      if (!settled)
      {
        // do not drive on a steering demand that is still being debounced
        Ws_write = 0.0;
      }
    }
    else
    {
      churn_filter_was_active_ = false;
    }
  }

  double alpha_delta = abs(alpha_write - alpha_read);
  double scale;
  // in non-exact mode, reduce wheel speed until the target angle has been reached
  if(!use_exact_mode_)
  {
      // reduce wheel speed until the target angle has been reached
    if (alpha_delta < M_PI / 6)
    {
      scale = 1.0;
    }
    else if (alpha_delta > M_PI_2)
    {
      scale = 0.01;
    }
    else
    {
      // TODO(anyone): find the best function, e.g convex power functions
      scale = cos(alpha_delta);
    }
  }
  else {
    scale = (alpha_delta < exact_mode_threshold_) ? 1.0 : 0.0;
  }

  Ws_write *= scale;

  auto & last_command = previous_commands_.back();
  auto & second_to_last_command = previous_commands_.front();

  // The measured angle: the wheel still pushes sideways while it turns back to straight.
  limiter_traction_.set_steering_angle(alpha_read);
  limiter_traction_.limit(
    Ws_write, last_command.speed, second_to_last_command.speed, period.seconds());

  // Update stationary timer - consider both linear and steering motion
  if (stationary) {
    stationary_timer_ += period.seconds();
  } else {
    stationary_timer_ = 0.0;
  }

  // Choose appropriate steering limiter based on conditions
  const bool stationary_limits_by_time =
    stationary_time_threshold_ > 0.0 && stationary_timer_ >= stationary_time_threshold_;
  if (churn_debouncing || stationary_limits_by_time) {
    // Use the stationary limiter while the churn filter is still debouncing a
    // demand or (if enabled) when at low speed for extended time. Once the
    // debounced demand has settled the wheel is moved there with the regular
    // low-speed limits: crawling to a settled target only kept the robot
    // standing (wheel speed is scaled down while the steering error is large)
    // and made every stop cost a full progress-checker timeout.
    limiter_steering_stationary_.limit(
      alpha_write, last_command.steering_angle, second_to_last_command.steering_angle,
      period.seconds());
  } else if (current_linear_speed < low_speed_threshold_) {
    // Use low speed limiter when speed is below threshold
    limiter_steering_low_speed_.limit(
      alpha_write, last_command.steering_angle, second_to_last_command.steering_angle,
      period.seconds());
  } else {
    // Use standard limiter for normal operation
    limiter_steering_.limit(
      alpha_write, last_command.steering_angle, second_to_last_command.steering_angle,
      period.seconds());
  }

  if (params_.open_loop)
  {
    // Convert the clipped wheel commands back to linear/angular velocities for odometry
    double clipped_linear_vel = Ws_write * params_.wheel_radius * std::cos(alpha_write);
    double clipped_angular_vel = (std::abs(alpha_write) > 1e-6) ?
      clipped_linear_vel * std::tan(alpha_write) / params_.wheelbase : 0.0;
    if (odometry_.hasPivotModel())
    {
      // same forward model as the closed loop (deadband, L(delta)) at the commanded steering
      double clipped_lateral_vel;
      odometry_.wheelToTwist(
        Ws_write, alpha_write, clipped_linear_vel, clipped_lateral_vel, clipped_angular_vel);
    }

    odometry_.updateOpenLoop(clipped_linear_vel, clipped_angular_vel, period, alpha_write);
  }
  else
  {
    if (std::isnan(Ws_read) || std::isnan(alpha_read))
    {
      RCLCPP_ERROR(get_node()->get_logger(), "Could not read feedback value");
      return controller_interface::return_type::ERROR;
    }
    odometry_.update(Ws_read, alpha_read, period);
  }

  previous_commands_.pop();
  AckermannDrive ackermann_command;
  // speed in AckermannDrive is defined as desired forward speed (m/s) but it is used here as wheel
  // speed (rad/s)
  ackermann_command.speed = static_cast<float>(Ws_write);
  ackermann_command.steering_angle = static_cast<float>(alpha_write);
  previous_commands_.emplace(ackermann_command);

  //  Publish ackermann command
  if (params_.publish_ackermann_command && realtime_ackermann_command_publisher_->trylock())
  {
    auto & realtime_ackermann_command = realtime_ackermann_command_publisher_->msg_;
    // speed in AckermannDrive is defined desired forward speed (m/s) but we use it here as wheel
    // speed (rad/s)
    realtime_ackermann_command.speed = static_cast<float>(Ws_write);
    realtime_ackermann_command.steering_angle = static_cast<float>(alpha_write);
    realtime_ackermann_command_publisher_->unlockAndPublish();
  }

  traction_joint_[0].velocity_command.get().set_value(Ws_write);
  steering_joint_[0].position_command.get().set_value(alpha_write);
  return controller_interface::return_type::OK;
}

CallbackReturn TricycleController::on_configure(const rclcpp_lifecycle::State & /*previous_state*/)
{
  auto logger = get_node()->get_logger();

  // update parameters if they have changed
  if (param_listener_->is_old(params_))
  {
    params_ = param_listener_->get_params();
    RCLCPP_INFO(logger, "Parameters were updated");
  }

  odometry_.setWheelParams(params_.wheelbase, params_.wheel_radius);
  odometry_.setVelocityRollingWindowSize(static_cast<size_t>(params_.velocity_rolling_window_size));
  try
  {
    odometry_.setPivotOffset(params_.pivot_offset, params_.pivot_offset_full_steer);
    odometry_.setSteeringDeadband(params_.steering_deadband);
  }
  catch (const std::invalid_argument & e)
  {
    RCLCPP_ERROR(logger, "Error configuring the pivot model: %s", e.what());
    return CallbackReturn::ERROR;
  }
  // L(delta) = wheelbase + pivot_offset + pivot_offset_full_steer * sin^2(delta) must stay > 0
  if (!(params_.wheelbase + params_.pivot_offset + std::min(0.0, params_.pivot_offset_full_steer) >
        0.0))
  {
    RCLCPP_ERROR(
      logger, "Pivot model: wheelbase + pivot_offset (+ pivot_offset_full_steer) must be > 0");
    return CallbackReturn::ERROR;
  }
  if (odometry_.hasPivotModel())
  {
    RCLCPP_INFO(
      logger,
      "Pivot model: wheelbase %.4f m, pivot %.3f + %.3f * sin^2(steering) m behind base_link, "
      "steering deadband %.5f rad",
      params_.wheelbase, params_.pivot_offset, params_.pivot_offset_full_steer,
      params_.steering_deadband);
  }

  cmd_vel_timeout_ = std::chrono::milliseconds{params_.cmd_vel_timeout};
  params_.publish_ackermann_command =
    get_node()->get_parameter("publish_ackermann_command").as_bool();
  exact_mode_threshold_ = params_.exact_mode_threshold;
  low_speed_threshold_ = get_node()->get_parameter("low_speed_threshold").as_double();
  stationary_time_threshold_ = get_node()->get_parameter("stationary_time_threshold").as_double();

  try
  {
    limiter_traction_ = TractionLimiter(
      params_.traction.min_velocity, params_.traction.max_velocity,
      params_.traction.min_acceleration, params_.traction.max_acceleration,
      params_.traction.min_deceleration, params_.traction.max_deceleration,
      params_.traction.min_jerk, params_.traction.max_jerk);
    limiter_traction_.set_max_acceleration_full_steer(
      params_.traction.max_acceleration_full_steer);
    limiter_traction_.set_max_acceleration_jerk(params_.traction.max_acceleration_jerk);
  }
  catch (const std::invalid_argument & e)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Error configuring traction limiter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  try
  {
    limiter_steering_ = SteeringLimiter(
      params_.steering.min_position, params_.steering.max_position, params_.steering.min_velocity,
      params_.steering.max_velocity, params_.steering.min_acceleration,
      params_.steering.max_acceleration, params_.steering.min_deceleration,
      params_.steering.max_deceleration);
  }
  catch (const std::invalid_argument & e)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Error configuring steering limiter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  try
  {
    limiter_steering_low_speed_ = SteeringLimiter(
      params_.steering_low_speed.min_position, params_.steering_low_speed.max_position,
      params_.steering_low_speed.min_velocity, params_.steering_low_speed.max_velocity,
      params_.steering_low_speed.min_acceleration, params_.steering_low_speed.max_acceleration,
      params_.steering_low_speed.min_deceleration, params_.steering_low_speed.max_deceleration);
  }
  catch (const std::invalid_argument & e)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Error configuring low speed steering limiter: %s", e.what());
    return CallbackReturn::ERROR;
  }
  try
  {
    limiter_steering_stationary_ = SteeringLimiter(
      params_.steering_stationary.min_position, params_.steering_stationary.max_position,
      params_.steering_stationary.min_velocity, params_.steering_stationary.max_velocity,
      params_.steering_stationary.min_acceleration, params_.steering_stationary.max_acceleration,
      params_.steering_stationary.min_deceleration, params_.steering_stationary.max_deceleration);
  }
  catch (const std::invalid_argument & e)
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Error configuring stationary steering limiter: %s", e.what());
    return CallbackReturn::ERROR;
  }

  if (!reset())
  {
    return CallbackReturn::ERROR;
  }

  last_command_msg_ = std::make_shared<TwistStamped>();
  received_velocity_msg_ptr_.set([this](std::shared_ptr<TwistStamped> & stored_value)
                                 { stored_value = last_command_msg_; });
  // Fill last two commands with default constructed commands
  const AckermannDrive empty_ackermann_drive;
  previous_commands_.emplace(empty_ackermann_drive);
  previous_commands_.emplace(empty_ackermann_drive);

  // initialize ackermann command publisher
  if (params_.publish_ackermann_command)
  {
    ackermann_command_publisher_ = get_node()->create_publisher<AckermannDrive>(
      DEFAULT_ACKERMANN_OUT_TOPIC, rclcpp::SystemDefaultsQoS());
    realtime_ackermann_command_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<AckermannDrive>>(
        ackermann_command_publisher_);
  }

  // initialize steering churn state publishers
  churn_active_publisher_ = get_node()->create_publisher<std_msgs::msg::Bool>(
    DEFAULT_CHURN_ACTIVE_TOPIC, rclcpp::SystemDefaultsQoS());
  realtime_churn_active_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Bool>>(
      churn_active_publisher_);
  churn_event_publisher_ = get_node()->create_publisher<std_msgs::msg::String>(
    DEFAULT_CHURN_EVENT_TOPIC, rclcpp::SystemDefaultsQoS());
  realtime_churn_event_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::String>>(
      churn_event_publisher_);

  // initialize command subscriber
  velocity_command_subscriber_ = get_node()->create_subscription<TwistStamped>(
    DEFAULT_COMMAND_TOPIC, rclcpp::SystemDefaultsQoS(),
    [this](const std::shared_ptr<TwistStamped> msg) -> void
    {
      if (!subscriber_is_active_)
      {
        RCLCPP_WARN(get_node()->get_logger(), "Can't accept new commands. subscriber is inactive");
        return;
      }
      if ((msg->header.stamp.sec == 0) && (msg->header.stamp.nanosec == 0))
      {
        RCLCPP_WARN_ONCE(
          get_node()->get_logger(),
          "Received TwistStamped with zero timestamp, setting it to current "
          "time, this message will only be shown once");
        msg->header.stamp = get_node()->get_clock()->now();
      }
      received_velocity_msg_ptr_.set([msg](std::shared_ptr<TwistStamped> & stored_value)
                                     { stored_value = std::move(msg); });
    });

  // initialize odometry publisher and message
  odometry_publisher_ = get_node()->create_publisher<nav_msgs::msg::Odometry>(
    DEFAULT_ODOMETRY_TOPIC, rclcpp::SystemDefaultsQoS());
  realtime_odometry_publisher_ =
    std::make_shared<realtime_tools::RealtimePublisher<nav_msgs::msg::Odometry>>(
      odometry_publisher_);

  auto & odometry_message = realtime_odometry_publisher_->msg_;
  odometry_message.header.frame_id = params_.odom_frame_id;
  odometry_message.child_frame_id = params_.base_frame_id;

  // initialize odom values zeros
  odometry_message.twist =
    geometry_msgs::msg::TwistWithCovariance(rosidl_runtime_cpp::MessageInitialization::ALL);

  constexpr size_t NUM_DIMENSIONS = 6;
  for (size_t index = 0; index < 6; ++index)
  {
    // 0, 7, 14, 21, 28, 35
    const size_t diagonal_index = NUM_DIMENSIONS * index + index;
    odometry_message.pose.covariance[diagonal_index] = params_.pose_covariance_diagonal[index];
    odometry_message.twist.covariance[diagonal_index] = params_.twist_covariance_diagonal[index];
  }

  // initialize transform publisher and message
  if (params_.enable_odom_tf)
  {
    odometry_transform_publisher_ = get_node()->create_publisher<tf2_msgs::msg::TFMessage>(
      DEFAULT_TRANSFORM_TOPIC, rclcpp::SystemDefaultsQoS());
    realtime_odometry_transform_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<tf2_msgs::msg::TFMessage>>(
        odometry_transform_publisher_);

    // keeping track of odom and base_link transforms only
    auto & odometry_transform_message = realtime_odometry_transform_publisher_->msg_;
    odometry_transform_message.transforms.resize(1);
    odometry_transform_message.transforms.front().header.frame_id = params_.odom_frame_id;
    odometry_transform_message.transforms.front().child_frame_id = params_.base_frame_id;
  }

  // Create odom reset service
  reset_odom_service_ = get_node()->create_service<std_srvs::srv::Empty>(
    DEFAULT_RESET_ODOM_SERVICE, std::bind(
                                  &TricycleController::reset_odometry, this, std::placeholders::_1,
                                  std::placeholders::_2, std::placeholders::_3));

  // Create set exact mode service
  set_exact_mode_service_ = get_node()->create_service<tricycle_controller_msgs::srv::SetExactMode>(
    DEFAULT_SET_EXACT_MODE_SERVICE,
    std::bind(
      &TricycleController::set_exact_mode, this, std::placeholders::_1, std::placeholders::_2,
      std::placeholders::_3));

  set_steering_service_ = get_node()->create_service<tricycle_controller_msgs::srv::SetSteering>(
    DEFAULT_SET_STEERING_SERVICE,
    std::bind(
      &TricycleController::set_steering, this, std::placeholders::_1, std::placeholders::_2,
      std::placeholders::_3));

  return CallbackReturn::SUCCESS;
}

CallbackReturn TricycleController::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_node()->get_logger(), "On activate: Initialize Joints");

  // Initialize the joints
  const auto wheel_front_result = get_traction(params_.traction_joint_name, traction_joint_);
  const auto steering_result = get_steering(params_.steering_joint_name, steering_joint_);
  if (wheel_front_result == CallbackReturn::ERROR || steering_result == CallbackReturn::ERROR)
  {
    return CallbackReturn::ERROR;
  }
  if (traction_joint_.empty() || steering_joint_.empty())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Either steering or traction interfaces are non existent");
    return CallbackReturn::ERROR;
  }

  subscriber_is_active_ = true;

  RCLCPP_DEBUG(get_node()->get_logger(), "Subscriber and publisher are now active.");
  return CallbackReturn::SUCCESS;
}

CallbackReturn TricycleController::on_deactivate(const rclcpp_lifecycle::State &)
{
  subscriber_is_active_ = false;
  halt();
  return CallbackReturn::SUCCESS;
}

CallbackReturn TricycleController::on_cleanup(const rclcpp_lifecycle::State &)
{
  if (!reset())
  {
    return CallbackReturn::ERROR;
  }

  return CallbackReturn::SUCCESS;
}

CallbackReturn TricycleController::on_error(const rclcpp_lifecycle::State &)
{
  if (!reset())
  {
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

void TricycleController::reset_odometry(
  const std::shared_ptr<rmw_request_id_t> /*request_header*/,
  const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/)
{
  odometry_.resetOdometry();
  RCLCPP_INFO(get_node()->get_logger(), "Odometry successfully reset");
}

void TricycleController::set_exact_mode(
  const std::shared_ptr<rmw_request_id_t> /*request_header*/,
  const std::shared_ptr<tricycle_controller_msgs::srv::SetExactMode::Request> req,
  std::shared_ptr<tricycle_controller_msgs::srv::SetExactMode::Response> res)
{
  // 0 = unset: the configured parameter (30 deg by default, right for the
  // steering transitions of normal driving); a spin on the spot passes a tight
  // threshold so that the wheel is at lock before the robot moves.
  const double threshold = req->threshold == 0.0 ? params_.exact_mode_threshold : req->threshold;
  // <= 0 would never release traction, > pi is meaningless for a steering
  // error (NaN fails both comparisons and is rejected as well)
  if (!(threshold > 0.0 && threshold <= M_PI))
  {
    res->success = false;
    res->message = "exact mode threshold must be in (0, pi] rad";
    RCLCPP_WARN(
      get_node()->get_logger(), "Rejected exact mode threshold %.3f rad: %s", threshold,
      res->message.c_str());
    return;
  }
  res->success = true;

  // The caller (behavior tree) re-asserts the desired mode on every leg, so this
  // service is called far more often than the mode actually changes. Log the
  // transition, not the call, otherwise a single unchanged setting produces hundreds
  // of identical INFO records per run.
  const bool was_enabled = use_exact_mode_;
  const bool threshold_changed = threshold != exact_mode_threshold_;
  // threshold first: the real-time loop must never see the new mode with the old threshold
  exact_mode_threshold_ = threshold;
  keep_wheel_side_ = req->enable && req->keep_wheel_side;
  use_exact_mode_ = req->enable;
  if (req->enable && (!was_enabled || threshold_changed))
  {
    RCLCPP_INFO(get_node()->get_logger(), "Exact mode enabled (threshold %.3f rad)", threshold);
  }
  else if (!req->enable && was_enabled)
  {
    RCLCPP_INFO(get_node()->get_logger(), "Exact mode disabled");
  }
  else
  {
    RCLCPP_DEBUG(
      get_node()->get_logger(), "Exact mode already %s, nothing to do",
      req->enable ? "enabled" : "disabled");
  }
}

void TricycleController::set_steering(
  const std::shared_ptr<rmw_request_id_t> /*request_header*/,
  const std::shared_ptr<tricycle_controller_msgs::srv::SetSteering::Request> req,
  std::shared_ptr<tricycle_controller_msgs::srv::SetSteering::Response> res)
{
  // steering.max_position limits both directions (NaN = no limit, as in the limiter)
  const double limit = params_.steering.max_position;
  if (!std::isfinite(req->angle) || (std::isfinite(limit) && std::abs(req->angle) > limit))
  {
    res->success = false;
    res->message = "steering angle not finite or beyond steering.max_position";
    RCLCPP_WARN(
      get_node()->get_logger(), "Rejected steering target %.3f rad: %s", req->angle,
      res->message.c_str());
    return;
  }
  // target first: the real-time loop must never see the flag with the old target
  steering_target_ = req->angle;
  steering_target_active_ = true;
  res->success = true;
  RCLCPP_INFO(
    get_node()->get_logger(), "Steering target %.3f rad until the next motion command",
    req->angle);
}

bool TricycleController::reset()
{
  odometry_.resetOdometry();

  // release the old queue
  std::queue<AckermannDrive> empty_ackermann_drive;
  std::swap(previous_commands_, empty_ackermann_drive);

  traction_joint_.clear();
  steering_joint_.clear();

  subscriber_is_active_ = false;
  velocity_command_subscriber_.reset();

  // Reset stationary timer
  stationary_timer_ = 0.0;
  zero_command_since_ = -1.0;
  steering_target_active_ = false;

  // Reset churn monitor
  churn_events_.clear();
  last_demand_valid_ = false;
  last_demand_direction_ = 0;
  churn_active_ = false;
  churn_filter_was_active_ = false;
  churn_reversals_in_window_ = 0;
  churn_travel_in_window_ = 0.0;

  received_velocity_msg_ptr_.set(nullptr);
  return true;
}

void TricycleController::halt()
{
  traction_joint_[0].velocity_command.get().set_value(0.0);
  steering_joint_[0].position_command.get().set_value(0.0);
}

CallbackReturn TricycleController::get_traction(
  const std::string & traction_joint_name, std::vector<TractionHandle> & joint)
{
  RCLCPP_INFO(get_node()->get_logger(), "Get Wheel Joint Instance");

  // Lookup the velocity state interface
  const auto state_handle = std::find_if(
    state_interfaces_.cbegin(), state_interfaces_.cend(),
    [&traction_joint_name](const auto & interface)
    {
      return interface.get_prefix_name() == traction_joint_name &&
             interface.get_interface_name() == HW_IF_VELOCITY;
    });
  if (state_handle == state_interfaces_.cend())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Unable to obtain joint state handle for %s",
      traction_joint_name.c_str());
    return CallbackReturn::ERROR;
  }

  // Lookup the velocity command interface
  const auto command_handle = std::find_if(
    command_interfaces_.begin(), command_interfaces_.end(),
    [&traction_joint_name](const auto & interface)
    {
      return interface.get_prefix_name() == traction_joint_name &&
             interface.get_interface_name() == HW_IF_VELOCITY;
    });
  if (command_handle == command_interfaces_.end())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Unable to obtain joint state handle for %s",
      traction_joint_name.c_str());
    return CallbackReturn::ERROR;
  }

  // Create the traction joint instance
  joint.emplace_back(TractionHandle{std::ref(*state_handle), std::ref(*command_handle)});
  return CallbackReturn::SUCCESS;
}

CallbackReturn TricycleController::get_steering(
  const std::string & steering_joint_name, std::vector<SteeringHandle> & joint)
{
  RCLCPP_INFO(get_node()->get_logger(), "Get Steering Joint Instance");

  // Lookup the velocity state interface
  const auto state_handle = std::find_if(
    state_interfaces_.cbegin(), state_interfaces_.cend(),
    [&steering_joint_name](const auto & interface)
    {
      return interface.get_prefix_name() == steering_joint_name &&
             interface.get_interface_name() == HW_IF_POSITION;
    });
  if (state_handle == state_interfaces_.cend())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Unable to obtain joint state handle for %s",
      steering_joint_name.c_str());
    return CallbackReturn::ERROR;
  }

  // Lookup the velocity command interface
  const auto command_handle = std::find_if(
    command_interfaces_.begin(), command_interfaces_.end(),
    [&steering_joint_name](const auto & interface)
    {
      return interface.get_prefix_name() == steering_joint_name &&
             interface.get_interface_name() == HW_IF_POSITION;
    });
  if (command_handle == command_interfaces_.end())
  {
    RCLCPP_ERROR(
      get_node()->get_logger(), "Unable to obtain joint state handle for %s",
      steering_joint_name.c_str());
    return CallbackReturn::ERROR;
  }

  // Create the steering joint instance
  joint.emplace_back(SteeringHandle{std::ref(*state_handle), std::ref(*command_handle)});
  return CallbackReturn::SUCCESS;
}

double TricycleController::convert_trans_rot_vel_to_steering_angle(
  double Vx, double theta_dot, double wheelbase)
{
  if (theta_dot == 0 || Vx == 0)
  {
    return 0;
  }
  return std::atan(theta_dot * wheelbase / Vx);
}

bool TricycleController::apply_steering_hold(
  double linear_command, double angular_command, double now, double & alpha, double & Ws)
{
  const bool exactly_zero = linear_command == 0.0 && angular_command == 0.0;
  if (!exactly_zero)
  {
    zero_command_since_ = -1.0;
  }
  else if (zero_command_since_ < 0.0)
  {
    zero_command_since_ = now;
  }
  const bool zero_held =
    exactly_zero && now - zero_command_since_ < params_.steering_hold.zero_hold_time;
  const bool below_thresholds =
    std::abs(linear_command) < params_.steering_hold.linear_threshold &&
    std::abs(angular_command) < params_.steering_hold.angular_threshold;
  if ((exactly_zero && !zero_held) || !below_thresholds || previous_commands_.empty())
  {
    return false;
  }
  alpha = previous_commands_.back().steering_angle;
  Ws = 0.0;
  return true;
}

void TricycleController::update_churn_monitor(
  double alpha_demand, bool stationary, bool evidence_demand, double now)
{
  const auto & cfg = params_.steering_churn;

  if (!stationary)
  {
    // evidence is only collected while the robot stands still
    churn_events_.clear();
    last_demand_valid_ = false;
    last_demand_direction_ = 0;
  }
  else if (evidence_demand)
  {
    // spin-rule (+-90 deg for v == 0) and held demands are skipped here: the
    // next real demand is compared with the last real one
    if (!last_demand_valid_)
    {
      last_demand_ = alpha_demand;
      last_demand_valid_ = true;
    }
    const double step = alpha_demand - last_demand_;
    if (std::abs(step) >= cfg.min_step)
    {
      const int direction = step > 0.0 ? 1 : -1;
      const bool reversal = last_demand_direction_ != 0 && direction != last_demand_direction_;
      churn_events_.push_back(ChurnEvent{now, std::abs(step), reversal});
      last_demand_direction_ = direction;
      last_demand_ = alpha_demand;
    }
  }

  while (!churn_events_.empty() && now - churn_events_.front().time > cfg.window)
  {
    churn_events_.pop_front();
  }
  int reversals = 0;
  double travel = 0.0;
  for (const auto & e : churn_events_)
  {
    reversals += e.reversal ? 1 : 0;
    travel += e.travel;
  }
  churn_reversals_in_window_ = reversals;
  churn_travel_in_window_ = travel;

  const bool evidence = reversals >= cfg.reversal_threshold || travel >= cfg.travel_threshold;
  if (evidence)
  {
    churn_last_evidence_time_ = now;
    if (!churn_active_)
    {
      churn_active_ = true;
      churn_episode_start_time_ = now;
      RCLCPP_WARN(
        get_node()->get_logger(),
        "Steering churn while stationary: %d demand reversals and %.2f rad of steering demand "
        "travel within %.1f s. Debouncing the steering demand and applying the stationary "
        "steering limits.",
        reversals, travel, cfg.window);
      publish_churn_state(
        true, "start reversals=" + std::to_string(reversals) +
                " travel_rad=" + std::to_string(travel) +
                " window_s=" + std::to_string(cfg.window));
    }
  }
  else if (churn_active_ && now - churn_last_evidence_time_ > cfg.hold_time)
  {
    churn_active_ = false;
    const double duration = now - churn_episode_start_time_;
    RCLCPP_INFO(
      get_node()->get_logger(), "Steering churn episode ended after %.1f s", duration);
    publish_churn_state(false, "end duration_s=" + std::to_string(duration));
  }
}

double TricycleController::churn_filter(
  double alpha_demand, double now, double last_steering_cmd, bool & settled)
{
  const auto & cfg = params_.steering_churn;
  if (!churn_filter_was_active_)
  {
    // freeze the steering where the last command left it
    debounced_target_ = last_steering_cmd;
    pending_target_ = alpha_demand;
    pending_since_ = now;
    churn_filter_was_active_ = true;
  }
  if (std::abs(alpha_demand - pending_target_) > cfg.debounce_tolerance)
  {
    pending_target_ = alpha_demand;
    pending_since_ = now;
  }
  else if (now - pending_since_ >= cfg.debounce_time)
  {
    debounced_target_ = pending_target_;
  }
  settled = std::abs(alpha_demand - debounced_target_) <= cfg.debounce_tolerance;
  return debounced_target_;
}

void TricycleController::publish_churn_state(bool active, const std::string & text)
{
  if (realtime_churn_active_publisher_ && realtime_churn_active_publisher_->trylock())
  {
    realtime_churn_active_publisher_->msg_.data = active;
    realtime_churn_active_publisher_->unlockAndPublish();
  }
  if (realtime_churn_event_publisher_ && realtime_churn_event_publisher_->trylock())
  {
    realtime_churn_event_publisher_->msg_.data = text;
    realtime_churn_event_publisher_->unlockAndPublish();
  }
}

std::tuple<double, double> TricycleController::twist_to_ackermann(double Vx, double theta_dot)
{
  // using naming convention in http://users.isr.ist.utl.pt/~mir/cadeiras/robmovel/Kinematics.pdf
  double alpha, Ws;

  if (odometry_.hasPivotModel())
  {
    return twist_to_ackermann_pivot(Vx, theta_dot);
  }

  if (Vx == 0 && theta_dot != 0)
  {  // is spin action
    alpha = theta_dot > 0 ? M_PI_2 : -M_PI_2;
    Ws = abs(theta_dot) * params_.wheelbase / params_.wheel_radius;
    return std::make_tuple(alpha, Ws);
  }

  alpha = convert_trans_rot_vel_to_steering_angle(Vx, theta_dot, params_.wheelbase);
  Ws = Vx / (params_.wheel_radius * std::cos(alpha));
  return std::make_tuple(alpha, Ws);
}

std::tuple<double, double> TricycleController::twist_to_ackermann_pivot(
  double Vx, double theta_dot) const
{
  // Pivot model: the yaw rate arm is L(delta) = wheelbase + c(delta), evaluated at the COMMANDED
  // steering angle (never the measured one). v_y = c * w is not commandable and is not fed back.
  //
  // The steering deadband is deliberately NOT compensated here: adding +-b to the command would
  // make the steering jump by 2b whenever the commanded angle crosses 0 (straight driving with
  // small heading corrections), i.e. steering chatter. The path tracker's feedback absorbs the
  // small yaw-rate shortfall (b ~ 0.3 deg); the odometry models it so the pose stays right.
  const double r = params_.wheel_radius;
  if (Vx == 0.0)
  {
    if (theta_dot == 0.0)
    {
      return std::make_tuple(0.0, 0.0);
    }
    // spin: the wheel at +-90 deg drives the arm L(pi/2); keep_wheel_side is applied by the caller
    const double alpha = theta_dot > 0.0 ? M_PI_2 : -M_PI_2;
    return std::make_tuple(alpha, std::abs(theta_dot) * odometry_.yawRateWheelbase(alpha) / r);
  }
  if (theta_dot == 0.0)
  {
    return std::make_tuple(0.0, Vx / r);
  }
  // tan(delta) = w * L(delta) / Vx is implicit in delta: one fixed-point step from L = wheelbase.
  // The step contracts by ~c1 / (2 L) ~ 1 %, leaving < 1e-3 relative error for c1 <= 5 cm.
  // atan, not atan2: |delta| <= pi/2 also in reverse (Vx < 0 drives the wheel backwards).
  const double delta0 = std::atan(theta_dot * params_.wheelbase / Vx);
  const double alpha = std::atan(theta_dot * odometry_.yawRateWheelbase(delta0) / Vx);
  const double L = odometry_.yawRateWheelbase(alpha);
  // drive wheel speed: |v_d| = hypot(Vx, w * L), its sign the driving direction
  const double Ws = std::copysign(std::hypot(Vx, theta_dot * L), Vx) / r;
  return std::make_tuple(alpha, Ws);
}

}  // namespace tricycle_controller

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(
  tricycle_controller::TricycleController, controller_interface::ControllerInterface)
