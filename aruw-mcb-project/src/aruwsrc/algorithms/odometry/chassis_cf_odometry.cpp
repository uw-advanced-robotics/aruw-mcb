/*
 * Copyright (c) 2025 Advanced Robotics at the University of Washington <robomstr@uw.edu>
 *
 * This file is part of aruw-mcb.
 *
 * aruw-mcb is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * aruw-mcb is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with aruw-mcb.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "chassis_cf_odometry.hpp"

#include "tap/algorithms/math_user_utils.hpp"
#include "tap/algorithms/odometry/odometry_2d_tracker.hpp"
#include "tap/architecture/clock.hpp"

namespace aruwsrc::algorithms::odometry
{
ChassisCFOdometry::ChassisCFOdometry(
    tap::Drivers* drivers,
    const tap::control::chassis::ChassisSubsystemInterface& chassisSubsystem,
    tap::algorithms::odometry::ChassisWorldYawObserverInterface& chassisYawObserver,
    tap::communication::sensors::imu::ImuInterface& imu,
    const modm::Vector2f initPos,
    float imuOffset)
    : Subsystem(drivers),
      chassisSubsystem(chassisSubsystem),
      chassisYawObserver(chassisYawObserver),
      imu(imu),
      initPos(initPos),
      imuOffset(imuOffset)
{
    reset();
}

void ChassisCFOdometry::reset()
{
    location = modm::Location2D<float>(initPos.x, initPos.y, 0.0f);
    velocity = modm::Vector2f(0.0f, 0.0f);
    chassisYaw = 0.0f;
    prevTime = tap::arch::clock::getTimeMicroseconds();
}

void ChassisCFOdometry::update()
{
    const uint32_t currentTime = tap::arch::clock::getTimeMicroseconds();
    const float dt = static_cast<float>(currentTime - prevTime) / 1'000'000.0f;
    prevTime = currentTime;
    if (!chassisYawObserver.getChassisWorldYaw(&chassisYaw) || dt <= 0.0f ||
        dt > MAX_INTEGRATION_DT)
    {
        return;
    }

    modm::Matrix<float, 3, 1> chassisVelocity = chassisSubsystem.getActualVelocityChassisRelative();
    tap::algorithms::odometry::getVelocityWorldRelative(chassisVelocity, chassisYaw);

    chassis_x_vel = chassisVelocity[0][0];
    chassis_y_vel = chassisVelocity[1][0];

    // Get IMU acceleration data
    computeAccVelocities(&acc_x_vel, &acc_y_vel, dt);

    // Complementary filter time!
    float velocity_x = chassisTrustFactor * chassis_x_vel + (1.0 - chassisTrustFactor) * acc_x_vel;
    float velocity_y = chassisTrustFactor * chassis_y_vel + (1.0 - chassisTrustFactor) * acc_y_vel;

    velocity = modm::Vector2f(velocity_x, velocity_y);
    float position_x = location.getX() + velocity.x * dt;
    float position_y = location.getY() + velocity.y * dt;
    location.setPosition(position_x, position_y);
    location.setOrientation(chassisYaw);
}

void ChassisCFOdometry::transformImuAccels()
{
    float tempAx = imu.getAx();
    float tempAy = imu.getAy();
    acc_x = tempAx * std::cos(imuOffset) - tempAy * std::sin(imuOffset);
    acc_y = tempAx * std::sin(imuOffset) + tempAy * std::cos(imuOffset);
}

void ChassisCFOdometry::computeAccVelocities(float* acc_x_vel, float* acc_y_vel, const float dt)
{
    transformImuAccels();
    imuYaw = imu.getYaw();
    // Make sure accel data is in world frame
    tap::algorithms::rotateVector(&acc_x, &acc_y, chassisYaw);

    // Get current velocity
    float curr_x_vel = velocity.x;
    float curr_y_vel = velocity.y;

    // Update velocity
    *acc_x_vel = curr_x_vel + acc_x * dt;
    *acc_y_vel = curr_y_vel + acc_y * dt;
}

}  // namespace aruwsrc::algorithms::odometry
