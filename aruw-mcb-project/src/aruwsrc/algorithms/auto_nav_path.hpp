/*
 * Copyright (c) 2020-2024 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#ifndef AUTO_NAV_PATH_HPP_
#define AUTO_NAV_PATH_HPP_

#include <deque>

#include "tap/algorithms/math_user_utils.hpp"
#include "tap/algorithms/transforms/position.hpp"
#include "tap/algorithms/transforms/vector.hpp"

namespace aruwsrc::algorithms
{
/**
 * A linearly interpolated set points used for autonomous navigation. It's essentially a 2d
 * parametric function of arc length. It is interacted with via a path 'parameter', which is a
 * point's distance along the path.
 */
class AutoNavPath
{
public:
    AutoNavPath() : setpointData(), pathChanged(false) {}

    template <typename Container>
    explicit AutoNavPath(const Container& points)
        : setpointData(std::begin(points), std::end(points)),
          pathChanged(false)
    {
    }

    /**
     * Appends the given point to the path.
     */
    void pushPoint(tap::algorithms::transforms::Position point);

    /**
     * Removes the first point from the path.
     */
    void popPoint();

    /**
     * Clears all points in the path.
     */
    void resetPath();

    /**
     * Returns whether the path doesn't have any points.
     */
    bool empty() const { return setpointData.empty(); }

    /**
     * Finds the closest position along the path to the given position and returns that position's
     * arc length parameterized value (its distance along the path).
     */
    float positionToClosestParameter(const tap::algorithms::transforms::Position pos) const;

    float estimateRobotProgress(const tap::algorithms::transforms::Position robotPos, const float lastRobotParam) const;

    /**
     * Returns the point the given distance along the path.
     */
    tap::algorithms::transforms::Position parametertoPosition(const float parameter) const;

    float totalDistance() const;

    /**
     * Returns whether the path was updated.
     */
    bool hasChanged() const;

    tap::algorithms::transforms::Position* getFinalPosition();

    inline void clearPathChanged() { pathChanged = false; }

    inline float distTo(
        const tap::algorithms::transforms::Position& position,
        const float parameter) const
    {
        return tap::algorithms::transforms::Position::distance(
            position,
            parametertoPosition(parameter));
    }

private:
    std::deque<tap::algorithms::transforms::Position> setpointData;
    bool pathChanged;

#if defined(PLATFORM_HOSTED) && defined(ENV_UNIT_TESTS)
public:
#endif
    float getClosestParameterOnSegment(
        tap::algorithms::transforms::Position current,
        tap::algorithms::transforms::Position p1,
        tap::algorithms::transforms::Position p2) const;
};

}  // namespace aruwsrc::algorithms

#endif  // AUTO_NAV_PATH_HPP_
