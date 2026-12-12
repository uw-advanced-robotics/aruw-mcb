/*
 * Copyright (c) 2026 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#include "odometry_registry.hpp"

#include "modm/architecture/interface/assert.h"

namespace aruwsrc::algorithms::odometry
{
namespace
{
constexpr std::size_t MAX_SOURCES = 4;  // max # of odometry sources
OdometrySource sources[MAX_SOURCES]{};
std::size_t sourceCount = 0;
}  // namespace

void OdometryRegistry::registerSource(
    const char* name,
    tap::algorithms::odometry::Odometry2DInterface* interface)
{
    modm_assert(name != nullptr, "OdometryRegistry", "Source name is null");
    modm_assert(interface != nullptr, "OdometryRegistry", "Source interface is null");
    if (name == nullptr || interface == nullptr)
    {
        return;
    }

    for (std::size_t i = 0; i < sourceCount; i++)
    {
        if (sources[i].interface == interface)
        {
            return;
        }
    }

    modm_assert(sourceCount < MAX_SOURCES, "OdometryRegistry", "Too many sources");
    if (sourceCount >= MAX_SOURCES)
    {
        return;
    }

    sources[sourceCount++] = {name, interface};
}

std::size_t OdometryRegistry::getSourceCount() { return sourceCount; }

const OdometrySource* OdometryRegistry::getSource(std::size_t index)
{
    return index < sourceCount ? &sources[index] : nullptr;
}
}  // namespace aruwsrc::algorithms::odometry
