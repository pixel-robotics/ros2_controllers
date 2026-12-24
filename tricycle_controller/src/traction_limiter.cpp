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

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "tricycle_controller/traction_limiter.hpp"

namespace tricycle_controller
{
TractionLimiter::TractionLimiter(
  double min_velocity, double max_velocity, double min_acceleration, double max_acceleration,
  double min_deceleration, double max_deceleration, double min_jerk, double max_jerk)
: min_velocity_(min_velocity),
  max_velocity_(max_velocity),
  min_acceleration_(min_acceleration),
  max_acceleration_(max_acceleration),
  min_deceleration_(min_deceleration),
  max_deceleration_(max_deceleration),
  min_jerk_(min_jerk),
  max_jerk_(max_jerk)
{
  if (!std::isnan(min_velocity_) && std::isnan(max_velocity_))
    max_velocity_ = 1000.0;  // Arbitrarily big number
  if (!std::isnan(max_velocity_) && std::isnan(min_velocity_)) min_velocity_ = 0.0;

  if (!std::isnan(min_acceleration_) && std::isnan(max_acceleration_)) max_acceleration_ = 1000.0;
  if (!std::isnan(max_acceleration_) && std::isnan(min_acceleration_)) min_acceleration_ = 0.0;

  if (!std::isnan(min_deceleration_) && std::isnan(max_deceleration_)) max_deceleration_ = 1000.0;
  if (!std::isnan(max_deceleration_) && std::isnan(min_deceleration_)) min_deceleration_ = 0.0;

  if (!std::isnan(min_jerk_) && std::isnan(max_jerk_)) max_jerk_ = 1000.0;
  if (!std::isnan(max_jerk_) && std::isnan(min_jerk_)) min_jerk_ = 0.0;

  const std::string error =
    " The positive limit will be applied to both directions. Setting different limits for positive "
    "and negative directions is not supported. Actuators are "
    "assumed to have the same constraints in both directions";
  if (min_velocity_ < 0 || max_velocity_ < 0)
  {
    throw std::invalid_argument("Velocity cannot be negative." + error);
  }

  if (min_velocity_ > max_velocity_)
  {
    throw std::invalid_argument("Min velocity cannot be greater than max velocity.");
  }

  if (min_acceleration_ < 0 || max_acceleration_ < 0)
  {
    throw std::invalid_argument("Acceleration limits cannot be negative." + error);
  }

  if (min_acceleration_ > max_acceleration_)
  {
    throw std::invalid_argument("Min acceleration cannot be greater than max acceleration.");
  }

  if (min_deceleration_ < 0 || max_deceleration_ < 0)
  {
    throw std::invalid_argument("Deceleration limits cannot be negative." + error);
  }

  if (min_deceleration_ > max_deceleration_)
  {
    throw std::invalid_argument("Min deceleration cannot be greater than max deceleration.");
  }

  if (min_jerk_ < 0 || max_jerk_ < 0)
  {
    throw std::invalid_argument("Jerk limits cannot be negative." + error);
  }

  if (min_jerk_ > max_jerk_)
  {
    throw std::invalid_argument("Min jerk cannot be greater than max jerk.");
  }

  max_acceleration_straight_ = max_acceleration_;
}

void TractionLimiter::set_max_acceleration_full_steer(double max_acceleration_full_steer)
{
  if (!std::isnan(max_acceleration_full_steer))
  {
    if (max_acceleration_full_steer < 0)
    {
      throw std::invalid_argument("Max acceleration at full steer cannot be negative.");
    }
    if (std::isnan(max_acceleration_straight_))
    {
      throw std::invalid_argument("Max acceleration at full steer needs max acceleration.");
    }
    if (max_acceleration_full_steer < min_acceleration_)
    {
      throw std::invalid_argument(
        "Max acceleration at full steer cannot be less than min acceleration.");
    }
  }
  max_acceleration_full_steer_ = max_acceleration_full_steer;
  max_acceleration_ = max_acceleration_straight_;
}

void TractionLimiter::set_steering_angle(double steering_angle)
{
  if (std::isnan(max_acceleration_full_steer_)) return;

  const double turned =
    std::isnan(steering_angle) ? 1.0 : std::min(std::fabs(steering_angle) / M_PI_2, 1.0);
  max_acceleration_ = max_acceleration_straight_ +
                      turned * (max_acceleration_full_steer_ - max_acceleration_straight_);
}

void TractionLimiter::set_max_acceleration_jerk(double max_acceleration_jerk)
{
  if (!std::isnan(max_acceleration_jerk))
  {
    if (max_acceleration_jerk <= 0)
    {
      throw std::invalid_argument("Max acceleration jerk must be positive.");
    }
    if (std::isnan(max_acceleration_))
    {
      throw std::invalid_argument("Max acceleration jerk needs max acceleration.");
    }
  }
  max_acceleration_jerk_ = max_acceleration_jerk;
}

double TractionLimiter::limit(double & v, double v0, double v1, double dt)
{
  const double tmp = v;

  if (!std::isnan(min_jerk_) && !std::isnan(max_jerk_)) limit_jerk(v, v0, v1, dt);
  if (!std::isnan(max_acceleration_jerk_)) limit_acceleration_jerk(v, v0, v1, dt);
  if (!std::isnan(min_acceleration_) && !std::isnan(max_acceleration_))
    limit_acceleration(v, v0, dt);
  if (!std::isnan(min_velocity_) && !std::isnan(max_velocity_)) limit_velocity(v);

  return tmp != 0.0 ? v / tmp : 1.0;
}

double TractionLimiter::limit_velocity(double & v)
{
  const double tmp = v;

  v = std::clamp(std::fabs(v), min_velocity_, max_velocity_);

  v *= tmp >= 0 ? 1 : -1;
  return tmp != 0.0 ? v / tmp : 1.0;
}

double TractionLimiter::limit_acceleration(double & v, double v0, double dt)
{
  const double tmp = v;

  // Reversal: brake to zero at the deceleration limit first. Judged by the magnitudes alone, a
  // command to the same speed in the other direction counts as speeding up and would brake at the
  // (much lower) acceleration limit.
  if (v * v0 < 0.0)
  {
    const bool limited = !std::isnan(max_deceleration_);
    const double dv = limited ? std::min(std::fabs(v0), max_deceleration_ * dt) : std::fabs(v0);
    v = v0 - std::copysign(dv, v0);
    return v / tmp;
  }

  double dv_min;
  double dv_max;
  if (std::fabs(v) >= std::fabs(v0))
  {
    dv_min = min_acceleration_ * dt;
    dv_max = max_acceleration_ * dt;
  }
  else
  {
    dv_min = min_deceleration_ * dt;
    dv_max = max_deceleration_ * dt;
  }
  double dv = std::clamp(std::fabs(v - v0), dv_min, dv_max);
  dv *= (v - v0 >= 0 ? 1 : -1);
  v = v0 + dv;

  return tmp != 0.0 ? v / tmp : 1.0;
}

void TractionLimiter::limit_acceleration_jerk(double & v, double v0, double v1, double dt)
{
  const double left = std::fabs(v) - std::fabs(v0);
  if (v * v0 < 0.0 || left <= 0.0) return;  // reversal or braking

  const double da = max_acceleration_jerk_ * dt;
  // build-up from the last acceleration (from 0 if the last command was slowing down)
  const double build_up = std::max((std::fabs(v0) - std::fabs(v1)) / dt, 0.0) + da;
  // fade-out: the highest acceleration that still falls to 0 at this rate within what is left
  const double fade_out =
    std::sqrt(0.25 * da * da + 2.0 * max_acceleration_jerk_ * left) - 0.5 * da;
  const double dv = std::min(left, std::min(build_up, fade_out) * dt);
  v = std::copysign(std::fabs(v0) + dv, v);
}

double TractionLimiter::limit_jerk(double & v, double v0, double v1, double dt)
{
  const double tmp = v;

  const double dv = v - v0;
  const double dv0 = v0 - v1;

  const double dt2 = 2. * dt * dt;

  const double da_min = min_jerk_ * dt2;
  const double da_max = max_jerk_ * dt2;

  double da = std::clamp(std::fabs(dv - dv0), da_min, da_max);
  da *= (dv - dv0 >= 0 ? 1 : -1);
  v = v0 + dv0 + da;

  return tmp != 0.0 ? v / tmp : 1.0;
}

}  // namespace tricycle_controller
