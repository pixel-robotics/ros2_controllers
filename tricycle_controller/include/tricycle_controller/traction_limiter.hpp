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

#ifndef TRICYCLE_CONTROLLER__TRACTION_LIMITER_HPP_
#define TRICYCLE_CONTROLLER__TRACTION_LIMITER_HPP_

#include <cmath>

namespace tricycle_controller
{
class TractionLimiter
{
public:
  /**
   * \brief Constructor
   *
   * Parameters are applied symmetrically for both directions, i.e., are applied
   * to the absolute value of the corresponding quantity.
   *
   * \warning
   * - Setting min_velocity: the robot can't stand still
   *
   * - Setting min_deceleration/min_acceleration: the robot can't move with constant velocity
   *
   * - Setting min_jerk: the robot can't move with constant acceleration
   *
   * \param [in] min_velocity Minimum velocity [m/s] or [rad/s]
   * \param [in] max_velocity Maximum velocity [m/s] or [rad/s]
   * \param [in] min_acceleration Minimum acceleration [m/s^2] or [rad/s^2]
   * \param [in] max_acceleration Maximum acceleration [m/s^2] or [rad/s^2]
   * \param [in] min_deceleration Minimum deceleration [m/s^2] or [rad/s^2]
   * \param [in] max_deceleration Maximum deceleration [m/s^2] or [rad/s^2]
   * \param [in] min_jerk Minimum jerk [m/s^3]
   * \param [in] max_jerk Maximum jerk [m/s^3]
   */
  TractionLimiter(
    double min_velocity = NAN, double max_velocity = NAN, double min_acceleration = NAN,
    double max_acceleration = NAN, double min_deceleration = NAN, double max_deceleration = NAN,
    double min_jerk = NAN, double max_jerk = NAN);

  /**
   * \brief Limit the velocity and acceleration
   * \param [in, out] v  Velocity [m/s] or [rad/s]
   * \param [in]      v0 Previous velocity to v  [m/s] or [rad/s]
   * \param [in]      v1 Previous velocity to v0 [m/s] or [rad/s]
   * \param [in]      dt Time step [s]
   * \return Limiting factor (1.0 if none)
   */
  double limit(double & v, double v0, double v1, double dt);

  /**
   * \brief Limit the velocity
   * \param [in, out] v Velocity [m/s] or [rad/s]
   * \return Limiting factor (1.0 if none)
   */
  double limit_velocity(double & v);

  /**
   * \brief Limit the acceleration
   * \param [in, out] v  Velocity [m/s] or [rad/s]
   * \param [in]      v0 Previous velocity [m/s] or [rad/s]
   * \param [in]      dt Time step [s]
   * \return Limiting factor (1.0 if none)
   */
  double limit_acceleration(double & v, double v0, double dt);

  /**
   * \brief Limit the change of the acceleration while speeding up (set_max_acceleration_jerk)
   * \param [in, out] v  Velocity
   * \param [in]      v0 Previous velocity to v
   * \param [in]      v1 Previous velocity to v0
   * \param [in]      dt Time step [s]
   */
  void limit_acceleration_jerk(double & v, double v0, double v1, double dt);

  /**
   * \brief Limit the jerk
   * \param [in, out] v  Velocity [m/s] or [rad/s]
   * \param [in]      v0 Previous velocity to v  [m/s] or [rad/s]
   * \param [in]      v1 Previous velocity to v0 [m/s] or [rad/s]
   * \param [in]      dt Time step [s]
   * \return Limiting factor (1.0 if none)
   * \see http://en.wikipedia.org/wiki/Jerk_%28physics%29#Motion_control
   */
  double limit_jerk(double & v, double v0, double v1, double dt);

  /**
   * \brief Lower the maximum acceleration with the steering angle
   *
   * max_acceleration of the constructor applies with the wheel straight and falls linearly to
   * this value at +-pi/2, where the drive wheel pushes the robot sideways and rocks the load.
   *
   * \param [in] max_acceleration_full_steer Maximum acceleration at +-pi/2, NAN = no scaling
   * \throws std::invalid_argument if negative, or set without max_acceleration
   */
  void set_max_acceleration_full_steer(double max_acceleration_full_steer);

  /**
   * \brief Apply the steering angle to the maximum acceleration, before limit()
   * \param [in] steering_angle Measured steering angle [rad]; NAN counts as full steer
   */
  void set_steering_angle(double steering_angle);

  /**
   * \brief Limit how fast the acceleration builds up and fades out while speeding up.
   *
   * Speeding up only: braking and reversals are not touched, so a stop is never stretched. Unlike
   * max_jerk the acceleration fades out before the commanded speed is reached (no overshoot).
   * \param max_acceleration_jerk [unit of velocity/s^2]; NaN turns it off
   */
  void set_max_acceleration_jerk(double max_acceleration_jerk);

private:
  // Velocity limits:
  double min_velocity_;
  double max_velocity_;

  // Acceleration limits:
  double min_acceleration_;
  double max_acceleration_;  // in use, see set_steering_angle()
  double max_acceleration_straight_;
  double max_acceleration_full_steer_ = NAN;
  double max_acceleration_jerk_ = NAN;

  // Deceleration limits:
  double min_deceleration_;
  double max_deceleration_;

  // Jerk limits:
  double min_jerk_;
  double max_jerk_;
};

}  // namespace tricycle_controller

#endif  // TRICYCLE_CONTROLLER__TRACTION_LIMITER_HPP_
