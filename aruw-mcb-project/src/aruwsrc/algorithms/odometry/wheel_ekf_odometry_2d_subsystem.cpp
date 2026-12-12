/*
 * Copyright (c) 2022 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#include "wheel_ekf_odometry_2d_subsystem.hpp"

#include "tap/drivers.hpp"

#include "odometry_registry.hpp"

namespace aruwsrc::algorithms::odometry
{
WheelEKFOdometry2DSubsystem::WheelEKFOdometry2DSubsystem(
    tap::Drivers& drivers,
    const tap::motor::DjiMotor* chassisMotors[4],
    tap::algorithms::odometry::ChassisWorldYawObserverInterface& yawObserver,
    tap::communication::sensors::imu::ImuInterface& imu,
    const modm::Vector2f initPos,
    aruwsrc::communication::rtt::RttTelemetry* telemetry)
    : Subsystem(&drivers),
      FourWheelEKFOdometry(chassisMotors, yawObserver, imu, initPos, telemetry)
{
    OdometryRegistry::registerSource("Wheel EKF Odometry", this);
}

void WheelEKFOdometry2DSubsystem::refresh() { update(); }

}  // namespace aruwsrc::algorithms::odometry
