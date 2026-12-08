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

#include "chassis_dead_reckoning_drive_command.hpp"

#include "tap/architecture/clock.hpp"

namespace aruwsrc::control::chassis
{
ChassisDeadReckoningDriveCommand::ChassisDeadReckoningDriveCommand(
    aruwsrc::control::chassis::HolonomicChassisSubsystem& chassis,
    std::vector<std::tuple<float, float, uint32_t>> appliedOutputs)
    : chassis(chassis)
{
    legs.reserve(appliedOutputs.size());
    for (const auto& output : appliedOutputs)
    {
        legs.push_back({std::get<0>(output), std::get<1>(output), std::get<2>(output)});
    }
    addSubsystemRequirement(&chassis);
}

void ChassisDeadReckoningDriveCommand::initialize()
{
    leg = 0;
    commandedX = 0.0f;
    commandedY = 0.0f;
    prevMs = tap::arch::clock::getTimeMilliseconds();
    legTimer.restart(legs[0].durationMs);
}

void ChassisDeadReckoningDriveCommand::execute()
{
    const uint32_t now = tap::arch::clock::getTimeMilliseconds();
    float dt = static_cast<float>(now - prevMs) / 1000.0f;
    prevMs = now;
    if (dt <= 0.0f || dt > 0.05f)
    {
        dt = 0.002f;
    }

    if (!chassis.allMotorsOnline())
    {
        commandedX = 0.0f;
        commandedY = 0.0f;
        chassis.setZeroRPM();
        legTimer.restart(legs[leg].durationMs);
        return;
    }

    if (legTimer.isExpired() && leg + 1 < legs.size())
    {
        leg++;
        legTimer.restart(legs[leg].durationMs);
    }

    const float wheelRpm = HolonomicChassisSubsystem::getMaxWheelSpeed();
    const float step = WHEEL_RPM_RAMP_PER_S * dt;
    commandedX = approach(commandedX, legs[leg].x * wheelRpm, step);
    commandedY = approach(commandedY, legs[leg].y * wheelRpm, step);
    chassis.setDesiredOutput(commandedX, commandedY, 0.0f);
}

bool ChassisDeadReckoningDriveCommand::isFinished() const
{
    return leg == legs.size() - 1 && legTimer.isExpired();
}

void ChassisDeadReckoningDriveCommand::end(bool)
{
    commandedX = 0.0f;
    commandedY = 0.0f;
    chassis.setDesiredOutput(0.0f, 0.0f, 0.0f);
    leg = 0;
}
}  // namespace aruwsrc::control::chassis