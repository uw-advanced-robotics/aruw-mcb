/*
 * Copyright (c) 2026-2026 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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
#ifndef CHASSIS_DEAD_RECKONING_DRIVE_COMMAND_HPP_
#define CHASSIS_DEAD_RECKONING_DRIVE_COMMAND_HPP_

#include <tuple>
#include <vector>

#include "tap/control/command.hpp"

#include "holonomic_chassis_subsystem.hpp"

namespace aruwsrc::control::chassis
{
/**
 * @param appliedOutputs The desired outputs to apply to the chassis, in the form of a tuple of (x,
 * y, durationMs). The command will drive the chassis in a pattern defined by the sequence of these
 * tuples.
 */
class ChassisDeadReckoningDriveCommand : public tap::control::Command
{
public:
    ChassisDeadReckoningDriveCommand(
        aruwsrc::control::chassis::HolonomicChassisSubsystem& chassis,
        std::vector<std::tuple<float, float, uint32_t>> appliedOutputs);

    void initialize() override;

    void execute() override;

    void end(bool interrupted) override;

    bool isFinished() const override;

    const char* getName() const override { return "Chassis dead reckoning drive command"; }

private:
    // Desired speed to chassis, ramped to avoid sudden changes in wheel RPM to avoid tripping motor
    // overcurrent protection
    static float approach(float current, float target, float maxDelta)
    {
        if (current < target)
        {
            return current + maxDelta > target ? target : current + maxDelta;
        }
        return current - maxDelta < target ? target : current - maxDelta;
    }

    aruwsrc::control::chassis::HolonomicChassisSubsystem& chassis;
    tap::arch::MilliTimeout legTimer;
    size_t leg = 0;
    float commandedX = 0.0f;
    float commandedY = 0.0f;
    uint32_t prevMs = 0;

    struct Leg
    {
        float x;
        float y;
        uint32_t durationMs;
    };

    static constexpr float WHEEL_RPM_RAMP_PER_S = 1500.0f;
    std::vector<Leg> legs;
};  // class ChassisDeadReckoningDriveCommand

}  // namespace aruwsrc::control::chassis
#endif  // CHASSIS_DEAD_RECKONING_DRIVE_COMMAND_HPP_
