/*
 * Copyright (c) 2026-2027 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#ifndef ENGINEER_KINEMATIC_CONSTANTS_HPP_
#define ENGINEER_KINEMATIC_CONSTANTS_HPP_

#include "tap/algorithms/transforms/position.hpp"
#include "tap/algorithms/transforms/transform.hpp"

#include "aruwsrc/algorithms/point_mass.hpp"

namespace aruwsrc::engineer::algorithms
{
static const tap::algorithms::transforms::Position CHASSIS_TO_TURRET_YAW_POS(0, 0, 0.22064);
static const tap::algorithms::transforms::Position TURRET_YAW_TO_TURRET_PITCH_POS(
    -0.025,
    0,
    0.16192);
static const tap::algorithms::transforms::Position TURRET_PITCH_TO_EXTENSION_ZERO_POS(
    0.237,
    0,
    0.099);
static const tap::algorithms::transforms::Transform WRIST_TO_END_EFFECTOR(0.0803, 0, 0, 0, 0, 0);
static const tap::algorithms::transforms::Transform EXTENSION_TO_VTM_GIMBAL(0, 0, 0, 0, 0, 0);
static const tap::algorithms::transforms::Transform TURRET_YAW_TO_CUBE_STORE_FRAME(
    -0.03089,
    0,
    0.19657,
    0,
    modm::toRadian(35.6),
    0);
// Physical mount rotation relative to turret yaw: roll -90 degrees, pitch/yaw zero.
// The optical RDF axis convention is handled separately by REALSENSE_MOUNT_TO_OPTICAL.
static const tap::algorithms::transforms::Transform TURRET_YAW_TO_REALSENSE(
    tap::algorithms::transforms::Position(0.09f, 0.0f, 0.08f),
    tap::algorithms::transforms::Orientation(modm::toRadian(-90.0f), 0.0f, 0.0f));
// The calibrated RealSense mount frame is forward/left/up (FLU). The optical frame is
// right/down/forward (RDF): p_mount = (z_optical, -x_optical, -y_optical).
static const tap::algorithms::transforms::Transform REALSENSE_MOUNT_TO_OPTICAL(
    0,
    0,
    0,
    -M_PI_2,
    0,
    -M_PI_2);
static const tap::algorithms::transforms::Transform CUBE_STORE_FRAME_TO_CUBE_DIST(0, 0, 0, 0, 0, 0);
inline constexpr float CUBE_STORE_RADIUS = 0.27100;
inline constexpr float CUBE_STORE_RADIUS_ANGLE = modm::toRadian(72);
static const tap::algorithms::transforms::Transform CUBE_STORE_CENTER_TO_CUBE_STORE_1(
    CUBE_STORE_RADIUS* cosf(CUBE_STORE_RADIUS_ANGLE),
    CUBE_STORE_RADIUS* sinf(CUBE_STORE_RADIUS_ANGLE),
    0.04343,
    0,
    modm::toRadian(-80),
    CUBE_STORE_RADIUS_ANGLE);
static const tap::algorithms::transforms::Transform CUBE_STORE_CENTER_TO_CUBE_STORE_2(
    CUBE_STORE_RADIUS* cosf(-CUBE_STORE_RADIUS_ANGLE),
    CUBE_STORE_RADIUS* sinf(-CUBE_STORE_RADIUS_ANGLE),
    0.04343,
    0,
    modm::toRadian(-80),
    -CUBE_STORE_RADIUS_ANGLE);

static const tap::algorithms::transforms::Transform END_EFFECTOR_TO_WRIST =
    WRIST_TO_END_EFFECTOR.getInverse();
static const tap::algorithms::transforms::Transform VTM_GIMBAL_TO_EXTENSION =
    EXTENSION_TO_VTM_GIMBAL.getInverse();
static const tap::algorithms::transforms::Transform CUBE_STORE_1_TO_CUBE_STORE_CENTER =
    CUBE_STORE_CENTER_TO_CUBE_STORE_1.getInverse();
static const tap::algorithms::transforms::Transform CUBE_STORE_2_TO_CUBE_STORE_CENTER =
    CUBE_STORE_CENTER_TO_CUBE_STORE_2.getInverse();
static const tap::algorithms::transforms::Transform TURRET_YAW_TO_CUBE_DIST =
    TURRET_YAW_TO_CUBE_STORE_FRAME.composeStatic(CUBE_STORE_FRAME_TO_CUBE_DIST);

// To simplify kinematic calculations, we usually treat the wrist roll joint as if it were also
// located in the differential. This is how far along its axis it's actually physically located
// static constexpr float TRUE_WRIST_ROLL_OFFSET = 0;

// Center of Masses
static const aruwsrc::algorithms::PointMass MASS_BEYOND_WRIST{
    .mass = 0.471,
    .location = tap::algorithms::transforms::Position(0.0457, -0.01134, 0)};
static constexpr float EXTENSION_STATIONARY_MASS = 1.255;
static constexpr float EXTENSION_MIDDLE_MASS = 0.987;
static constexpr float EXTENSION_END_MASS = 1.231;
static const aruwsrc::algorithms::PointMass MASS_BETWEEN_TURRET_PITCH_AND_WRIST_ZERO_EXT{
    .mass = EXTENSION_STATIONARY_MASS + EXTENSION_MIDDLE_MASS + EXTENSION_END_MASS,
    .location = tap::algorithms::transforms::Position(-0.02251, 0.00453, 0.06967)};

inline constexpr float EXT_TO_COM_POS_BETWEEN_TURRET_PITCH_AND_WRIST_SCALAR =
    0.2f;  // found empirically

inline const aruwsrc::algorithms::PointMass MASS_CUBE{
    .mass = 0.6f,
    .location =
        tap::algorithms::transforms::Position(0.1, 0, 0)};  // center of face to center of cube

}  // namespace aruwsrc::engineer::algorithms
#endif  // ENGINEER_KINEMATIC_CONSTANTS_HPP_
