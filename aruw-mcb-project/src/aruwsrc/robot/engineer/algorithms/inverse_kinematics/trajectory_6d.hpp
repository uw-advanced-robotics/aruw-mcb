/*
 * Copyright (c) 2025-2026 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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
#ifndef TRAJECTORY_6D_HPP_
#define TRAJECTORY_6D_HPP_

#include <array>
#include <cassert>
#include <cmath>

#include "tap/algorithms/math_user_utils.hpp"
#include "tap/algorithms/transforms/transform.hpp"

#include "modm/math/geometry/quaternion.hpp"

namespace aruwsrc::engineer::algorithms::inverse_kinematics
{
struct Waypoint
{
    tap::algorithms::transforms::Transform pose;
    float time;  // seconds
};

template <size_t LENGTH>
struct Trajectory6D
{
    static_assert(LENGTH > 0, "A trajectory must contain at least one waypoint");

    // Waypoint times must be strictly increasing, in seconds.
    std::array<Waypoint, LENGTH> waypoints;

    /**
     * Build an XYZ-only path with zero roll/pitch/yaw in the parent frame.
     * Only positions are transformed; the input frame's rotation is not used as a target
     * orientation. Positions are in meters and totalTime must be finite and positive (seconds).
     * N > 1 positions span [0, totalTime], with totalTime / (N - 1) between waypoints.
     * A single position is held for totalTime instead.
     * For embedded playback, use setFromPositions() on persistent storage to avoid a large
     * return-value temporary when assigning an existing trajectory.
     */
    static Trajectory6D<LENGTH> fromPositions(
        const std::array<tap::algorithms::transforms::Position, LENGTH>& positions,
        float totalTime,
        const tap::algorithms::transforms::Transform& parentToFrame =
            tap::algorithms::transforms::Transform())
    {
        Trajectory6D<LENGTH> result;
        result.setFromPositions(positions, totalTime, parentToFrame);
        return result;
    }

    /**
     * Populate existing storage with XYZ waypoints, using stack space independent of LENGTH.
     * This is the embedded-safe alternative to assigning the result of fromPositions().
     */
    void setFromPositions(
        const std::array<tap::algorithms::transforms::Position, LENGTH>& positions,
        float totalTime,
        const tap::algorithms::transforms::Transform& parentToFrame =
            tap::algorithms::transforms::Transform())
    {
        assert(std::isfinite(totalTime) && totalTime > 0);
        for (size_t i = 0; i < LENGTH; ++i)
        {
            waypoints[i].pose = tap::algorithms::transforms::Transform(
                parentToFrame.applyReverse(positions[i]),
                tap::algorithms::transforms::Orientation(0, 0, 0));
            if constexpr (LENGTH > 1)
            {
                waypoints[i].time = totalTime * (static_cast<float>(i) / (LENGTH - 1));
            }
            else
            {
                waypoints[i].time = totalTime;
            }
        }
    }

    /**
     * Build a rod-following path in existing storage. Tangents use the input positions' frame,
     * and are rotated into the parent frame WITHOUT translation (including for RDF input).
     * Tool +Y follows the tangent; tool +X is perpendicular and as close to parent +X as possible.
     * Tool +Z completes a right-handed orthonormal frame. IK converts this tool orientation to
     * joint angles; tangent components are never treated as Euler angles.
     * Near a forward-parallel tangent, use the previous approach axis, then parent +Z as fallback.
     * Invalid/zero tangents retain the previous orientation (identity for the first waypoint).
     */
    void setFromPositionsAndTangents(
        const std::array<tap::algorithms::transforms::Position, LENGTH>& positions,
        const std::array<tap::algorithms::transforms::Vector, LENGTH>& tangents,
        float totalTime,
        const tap::algorithms::transforms::Transform& parentToFrame =
            tap::algorithms::transforms::Transform())
    {
        using tap::algorithms::transforms::Orientation;
        using tap::algorithms::transforms::Vector;
        setFromPositions(positions, totalTime, parentToFrame);
        const Vector forward(1, 0, 0);
        Vector previousX = forward;
        Orientation previousOrientation(0, 0, 0);
        for (size_t i = 0; i < LENGTH; ++i)
        {
            // Vector overload applies rotation only: camera translation must not skew tangents.
            const Vector tangent = parentToFrame.applyReverse(tangents[i]);
            const float tangentLengthSq = tangent.magnitudeSq();
            if (!std::isfinite(tangentLengthSq) || tangentLengthSq < 1E-10f)
            {
                waypoints[i].pose.updateRotation(previousOrientation);
                continue;
            }
            const Vector y = tangent / sqrtf(tangentLengthSq);
            Vector x = forward - y * forward.dot(y);
            if (x.magnitudeSq() < 1E-6f)
            {
                x = previousX - y * previousX.dot(y);
                if (x.magnitudeSq() < 1E-6f)
                {
                    const Vector up(0, 0, 1);
                    x = up - y * up.dot(y);
                }
            }
            x = x.normalize();
            // Avoid a 180-degree approach-axis flip when crossing the forward singularity.
            if (x.dot(previousX) < 0) x = -x;
            const Vector z = x.cross(y).normalize();
            x = y.cross(z).normalize();
            previousOrientation = Orientation(tap::algorithms::CMSISMat<3, 3>(
                {x.x(), y.x(), z.x(), x.y(), y.y(), z.y(), x.z(), y.z(), z.z()}));
            waypoints[i].pose.updateRotation(previousOrientation);
            previousX = x;
        }
    }

    /**
     * Populate poses from complete input tool frames: normal = tool +X, binormal = tool +Y,
     * tangent = tool +Z. All directions are in the positions' frame (e.g. optical RDF) and use
     * rotation only when transformed to the parent frame. Positions also receive translation.
     * Preserve the normal exactly in direction; remove rounding error from the binormal using
     * Gram-Schmidt, then construct a right-handed tool +Z agreeing with the supplied tangent.
     * Invalid, degenerate, or left-handed frames retain the previous orientation (identity first).
     * Works in place with stack usage independent of the number of waypoints.
     */
    void setFromPositionsAndToolFrames(
        const std::array<tap::algorithms::transforms::Position, LENGTH>& positions,
        const std::array<tap::algorithms::transforms::Vector, LENGTH>& normals,
        const std::array<tap::algorithms::transforms::Vector, LENGTH>& binormals,
        const std::array<tap::algorithms::transforms::Vector, LENGTH>& tangents,
        float totalTime,
        const tap::algorithms::transforms::Transform& parentToFrame =
            tap::algorithms::transforms::Transform())
    {
        using tap::algorithms::transforms::Orientation;
        using tap::algorithms::transforms::Vector;
        setFromPositions(positions, totalTime, parentToFrame);
        Orientation previousOrientation(0, 0, 0);
        for (size_t i = 0; i < LENGTH; ++i)
        {
            const Vector normal = parentToFrame.applyReverse(normals[i]);
            const Vector binormal = parentToFrame.applyReverse(binormals[i]);
            const Vector tangent = parentToFrame.applyReverse(tangents[i]);
            const float normalLengthSq = normal.magnitudeSq();
            const float tangentLengthSq = tangent.magnitudeSq();
            if (!std::isfinite(normalLengthSq) || normalLengthSq < 1E-10f ||
                !std::isfinite(tangentLengthSq) || tangentLengthSq < 1E-10f)
            {
                waypoints[i].pose.updateRotation(previousOrientation);
                continue;
            }
            const Vector x = normal / sqrtf(normalLengthSq);
            const Vector projectedY = binormal - x * x.dot(binormal);
            const float projectedYLengthSq = projectedY.magnitudeSq();
            if (!std::isfinite(projectedYLengthSq) || projectedYLengthSq < 1E-10f)
            {
                waypoints[i].pose.updateRotation(previousOrientation);
                continue;
            }
            Vector y = projectedY / sqrtf(projectedYLengthSq);
            const Vector z = x.cross(y).normalize();
            if (z.dot(tangent) <= 0)
            {
                waypoints[i].pose.updateRotation(previousOrientation);
                continue;
            }
            y = z.cross(x).normalize();
            previousOrientation = Orientation(tap::algorithms::CMSISMat<3, 3>(
                {x.x(), y.x(), z.x(), x.y(), y.y(), z.y(), x.z(), y.z(), z.z()}));
            waypoints[i].pose.updateRotation(previousOrientation);
        }
    }

    /**
     * Express every pose in a new parent frame, preserving waypoint times and this trajectory.
     * For camera input, pass chassisToRealsense to convert camera-relative follower poses to
     * chassis-relative poses. Capture that transform once to keep the path fixed during playback.
     */
    Trajectory6D<LENGTH> transformedBy(
        const tap::algorithms::transforms::Transform& parentToFrame) const
    {
        Trajectory6D<LENGTH> result = *this;
        for (auto& waypoint : result.waypoints)
        {
            waypoint.pose = parentToFrame.composeStatic(waypoint.pose);
        }
        return result;
    }

    /**
     * Sample the path, optionally negating ONLY the sampled Euler roll in the trajectory frame.
     * Apply the sign change after interpolation so pitch, yaw, position, and timing remain those
     * of the original path at every sample, not just at its waypoints. Source poses are unchanged.
     */
    tap::algorithms::transforms::Transform atTime(float time, bool negateRoll = false) const
    {
        tap::algorithms::transforms::Transform pose;
        // Clamp at both ends, including the single-waypoint (hold-position) case.
        if (time <= waypoints.front().time)
        {
            pose = waypoints.front().pose;
        }
        else if (time >= waypoints.back().time)
        {
            pose = waypoints.back().pose;
        }
        else
        {
            size_t i = 0;
            while (i + 1 < LENGTH - 1 && waypoints[i + 1].time < time) i++;
            const float t =
                (time - waypoints[i].time) / (waypoints[i + 1].time - waypoints[i].time);
            pose = tap::algorithms::transforms::Transform::interpolate(
                waypoints[i].pose,
                waypoints[i + 1].pose,
                t);
        }
        if (negateRoll)
        {
            const auto& rotation = pose.getRotation();
            pose.updateRotation(rotation.roll(), -rotation.pitch(), rotation.yaw());
        }
        return pose;
    }
};

}  // namespace aruwsrc::engineer::algorithms::inverse_kinematics
#endif  // TRAJECTORY_6D_HPP_
