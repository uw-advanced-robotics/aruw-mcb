/*
 * Copyright (c) 2024 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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
#ifndef CHASSIS_AUTO_NAV_CONTROLLER_HPP_
#define CHASSIS_AUTO_NAV_CONTROLLER_HPP_

#include "tap/algorithms/ramp.hpp"
#include "tap/algorithms/transforms/position.hpp"
#include "tap/communication/serial/ref_serial_data.hpp"
#include "tap/drivers.hpp"

#include "aruwsrc/algorithms/auto_nav_path.hpp"
#include "aruwsrc/algorithms/interpolate.hpp"
#include "aruwsrc/control/cap-bank/cap_bank_subsystem.hpp"
#include "aruwsrc/control/chassis/beyblade_config.hpp"
#include "aruwsrc/control/chassis/controller/frame_relative_chassis_translation_controller.hpp"
#include "aruwsrc/control/chassis/holonomic_chassis_subsystem.hpp"
#include "aruwsrc/robot/sentry/algorithms/odometry/sentry_transform_adapter.hpp"

namespace aruwsrc::control::chassis::controller
{
class ChassisAutoNavController : public controller::FrameRelativeChassisTranslationController
{
public:
    // how much farther ahead along the path the robot movement aims for
    const float LOOKAHEAD_DISTANCE = 0.2f;

    // how long the controller takes to smoothly transition to an updated path
    const uint32_t PATH_TRANSITION_TIME_MILLIS = 0;

    // distance from setpoint under which robot is considered "on target"
    const float POS_ERROR_THRESHOLD = 0.01;

    const float MAX_TRANSLATION_ACCELERATION = 1.0f;

    inline ChassisAutoNavController(
        const tap::Drivers& drivers,
        const tap::algorithms::transforms::Transform& worldToChassis,
        aruwsrc::control::cap_bank::CapBankSubsystem* capBankSubsystem = nullptr,
        float translationalMotionThreshold = 0,
        float capbankEnergyThreshold = 0)
        : FrameRelativeChassisTranslationController(worldToChassis),
          drivers(drivers),
          lastSetPoint(tap::algorithms::transforms::Position(0, 0, 0)),
          worldToChassis(worldToChassis),
          capBankSubsystem(capBankSubsystem),
          translationalMotionThreshold(translationalMotionThreshold),
          capbankEnergyThreshold(capbankEnergyThreshold)
    {
    }

    void initialize() override;

    tap::algorithms::transforms::Vector runFrameRelativeTranslationController(
        const float maxSpeed) override;

    void stop();
    
    tap::algorithms::transforms::Position calculateSetPoint(
        tap::algorithms::transforms::Position current,
        float interpolationParameter,
        bool movementEnabled);

    bool atSetpoint();

    void pushPoint(tap::algorithms::transforms::Position newPoint);
    // Sets the maximum speed the chassis moves at, in units of Meters per Second
    inline void setDesiredSpeed(float speed) { this->translateSpeedRamp.setTarget(speed); }

    inline void attachPath(aruwsrc::algorithms::AutoNavPath* path) { this->path = path; }

private:
    const tap::Drivers& drivers;
    aruwsrc::algorithms::AutoNavPath* path = nullptr;
    tap::algorithms::transforms::Position lastSetPoint;
    const tap::algorithms::transforms::Transform& worldToChassis;

    tap::arch::MilliTimeout pathTransitionTimeout;

    tap::algorithms::Ramp translateSpeedRamp;
    aruwsrc::control::cap_bank::CapBankSubsystem* capBankSubsystem;

    float desiredSpeed = 0;

    const float translationalMotionThreshold;
    const float capbankEnergyThreshold;
};
}  // namespace aruwsrc::control::chassis::controller

#endif  // CHASSIS_AUTO_NAV_CONTROLLER_HPP_
