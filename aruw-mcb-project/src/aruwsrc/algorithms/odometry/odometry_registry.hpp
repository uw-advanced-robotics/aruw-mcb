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

#ifndef ODOMETRY_REGISTRY_HPP_
#define ODOMETRY_REGISTRY_HPP_

#include <cstddef>

#include "tap/algorithms/odometry/odometry_2d_interface.hpp"

namespace aruwsrc::algorithms::odometry
{
struct OdometrySource
{
    const char* name;
    tap::algorithms::odometry::Odometry2DInterface* interface;
};

class OdometryRegistry
{
public:
    static void registerSource(
        const char* name,
        tap::algorithms::odometry::Odometry2DInterface* interface);

    static std::size_t getSourceCount();

    static const OdometrySource* getSource(std::size_t index);
};
}  // namespace aruwsrc::algorithms::odometry

#endif  // ODOMETRY_REGISTRY_HPP_
