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

#include <limits>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "tap/algorithms/math_user_utils.hpp"
#include "tap/communication/sensors/current/analog_current_sensor.hpp"
#include "tap/control/repeat_command.hpp"
#include "tap/drivers.hpp"
#include "tap/mock/abstract_imu_mock.hpp"
#include "tap/mock/encoder_interface_mock.hpp"
#include "tap/mock/motor_interface_mock.hpp"
#include "tap/mock/odometry_2d_interface_mock.hpp"

#include "aruwsrc/control/turret/algorithms/chassis_frame_turret_controller.hpp"
#include "aruwsrc/robot/engineer/algorithms/engineer_transforms.hpp"
#include "aruwsrc/robot/engineer/algorithms/inverse_kinematics/trajectory_6d.hpp"
#include "aruwsrc/robot/engineer/algorithms/inverse_kinematics/trajectory_ik_command.hpp"

using namespace testing;
using namespace tap::algorithms::transforms;
using namespace aruwsrc::engineer::algorithms::inverse_kinematics;

const float EPS = 1E-5;

inline void expectEq(const Position& actual, const Position& expected, const float epsilon = EPS)
{
    EXPECT_NEAR(actual.x(), expected.x(), epsilon);
    EXPECT_NEAR(actual.y(), expected.y(), epsilon);
    EXPECT_NEAR(actual.z(), expected.z(), epsilon);
}

inline void expectEq(const Vector& actual, const Vector& expected, const float epsilon = EPS)
{
    EXPECT_NEAR(actual.x(), expected.x(), epsilon);
    EXPECT_NEAR(actual.y(), expected.y(), epsilon);
    EXPECT_NEAR(actual.z(), expected.z(), epsilon);
}

inline void expectEq(
    const DynamicPosition& actual,
    const DynamicPosition& expected,
    const float epsilon = EPS)
{
    expectEq(actual.getPosition(), expected.getPosition(), epsilon);
    expectEq(actual.getVelocity(), expected.getVelocity(), epsilon);
    expectEq(actual.getAcceleration(), expected.getAcceleration(), epsilon);
}

inline void expectEq(
    const Orientation& actual,
    const Orientation& expected,
    const float epsilon = EPS)
{
    EXPECT_NEAR(actual.roll(), expected.roll(), epsilon);
    EXPECT_NEAR(actual.pitch(), expected.pitch(), epsilon);
    EXPECT_NEAR(actual.yaw(), expected.yaw(), epsilon);
}

inline void expectEq(
    const AngularVelocity& actual,
    const AngularVelocity& expected,
    const float epsilon = EPS)
{
    EXPECT_NEAR(actual.getRollVelocity(), expected.getRollVelocity(), epsilon);
    EXPECT_NEAR(actual.getPitchVelocity(), expected.getPitchVelocity(), epsilon);
    EXPECT_NEAR(actual.getYawVelocity(), expected.getYawVelocity(), epsilon);
}

inline void expectEq(
    const DynamicOrientation& actual,
    const DynamicOrientation& expected,
    const float epsilon = EPS)
{
    expectEq(actual.getRotation(), expected.getRotation(), epsilon);
    expectEq(actual.getAngularVelocity(), expected.getAngularVelocity(), epsilon);
}

inline void expectStaticEq(
    const Transform& actual,
    const Transform& expected,
    const float epsilon = EPS)
{
    expectEq(actual.getTranslation(), expected.getTranslation(), epsilon);
    expectEq(actual.getRotation(), expected.getRotation(), epsilon);
}

inline void expectEq(const Transform& actual, const Transform& expected, const float epsilon = EPS)
{
    expectEq(actual.getDynamicTranslation(), expected.getDynamicTranslation(), epsilon);
    expectEq(actual.getDynamicOrientation(), expected.getDynamicOrientation(), epsilon);
}

TEST(Trajectory6d, two_waypoint_identical)
{
    Trajectory6D<2> t{
        {{{
              .pose = tap::algorithms::transforms::Transform(),
              .time = 0.0f,
          },
          {
              .pose = tap::algorithms::transforms::Transform(),
              .time = 1.0f,
          }}}};

    for (float i = 0; i <= 1; i += 0.1)
    {
        Transform expected = tap::algorithms::transforms::Transform();
        expectEq(t.atTime(i), expected);
    }
}

TEST(Trajectory6d, two_waypoint_translation_only)
{
    Trajectory6D<2> t{
        {{{
              .pose = tap::algorithms::transforms::Transform(),
              .time = 0.0f,
          },
          {
              .pose = tap::algorithms::transforms::Transform(1, 1, 1, 0, 0, 0),
              .time = 1.0f,
          }}}};

    for (float i = 0; i <= 1; i += 0.1)
    {
        Transform expected = tap::algorithms::transforms::Transform(i, i, i, 0, 0, 0);
        expectEq(t.atTime(i), expected);
    }
}

TEST(Trajectory6d, two_waypoint_yaw_only)
{
    Trajectory6D<2> t{
        {{{
              .pose = tap::algorithms::transforms::Transform(),
              .time = 0.0f,
          },
          {
              .pose = tap::algorithms::transforms::Transform(0, 0, 0, 0, 0, 3),
              .time = 1.0f,
          }}}};

    for (float i = 0; i <= 1; i += 0.1)
    {
        Transform expected = tap::algorithms::transforms::Transform(0, 0, 0, 0, 0, i * 3);
        expectEq(t.atTime(i), expected);
    }
}

TEST(Trajectory6d, two_waypoint_pitch_only)
{
    Trajectory6D<2> t{
        {{{
              .pose = tap::algorithms::transforms::Transform(0, 0, 0, 0, -1.5, 0),
              .time = 0.0f,
          },
          {
              .pose = tap::algorithms::transforms::Transform(0, 0, 0, 0, 1.5, 0),
              .time = 1.0f,
          }}}};

    for (float i = 0.1; i < 1 - 1e-5; i += 0.1)
    {
        Transform expected = tap::algorithms::transforms::Transform(0, 0, 0, 0, i * 3 - 1.5, 0);
        expectEq(t.atTime(i), expected);
    }
}

TEST(Trajectory6d, two_waypoint_roll_only)
{
    Trajectory6D<2> t{
        {{{
              .pose = tap::algorithms::transforms::Transform(),
              .time = 0.0f,
          },
          {
              .pose = tap::algorithms::transforms::Transform(0, 0, 0, 3, 0, 0),
              .time = 1.0f,
          }}}};

    for (float i = 0; i <= 1; i += 0.1)
    {
        Transform expected = tap::algorithms::transforms::Transform(0, 0, 0, i * 3, 0, 0);
        expectEq(t.atTime(i), expected);
    }
}

TEST(Trajectory6d, clamps_before_first_and_after_last_waypoint)
{
    Trajectory6D<2> trajectory{
        {{{.pose = Transform(1, 2, 3, 0.1f, 0.2f, 0.3f), .time = 1.0f},
          {.pose = Transform(4, 5, 6, 0.3f, 0.2f, 0.1f), .time = 3.0f}}}};

    expectEq(trajectory.atTime(-1.0f), trajectory.waypoints.front().pose);
    expectEq(trajectory.atTime(1.0f), trajectory.waypoints.front().pose);
    expectEq(trajectory.atTime(3.0f), trajectory.waypoints.back().pose);
    expectEq(trajectory.atTime(3.002f), trajectory.waypoints.back().pose);
    expectEq(trajectory.atTime(100.0f), trajectory.waypoints.back().pose);
}

TEST(Trajectory6d, single_waypoint_holds_pose_at_all_times)
{
    Trajectory6D<1> trajectory{{{{.pose = Transform(1, 2, 3, 0.1f, 0.2f, 0.3f), .time = 1.0f}}}};

    for (float time : {-1.0f, 0.0f, 1.0f, 2.0f, 100.0f})
    {
        expectEq(trajectory.atTime(time), trajectory.waypoints.front().pose);
    }
}

TEST(Trajectory6d, xyz_positions_have_uniform_times_and_zero_parent_frame_orientation)
{
    const std::array positions{Position(1, 0, 0), Position(2, 0.1f, 0), Position(3, 0, 0.2f)};
    const Transform chassisToCamera(0.2f, 0.3f, 0.4f, 0.2f, -0.3f, 0.7f);
    const auto trajectory =
        Trajectory6D<positions.size()>::fromPositions(positions, 5.0f, chassisToCamera);

    for (size_t i = 0; i < positions.size(); ++i)
    {
        EXPECT_FLOAT_EQ(trajectory.waypoints[i].time, i * 2.5f);
        expectEq(
            trajectory.waypoints[i].pose.getTranslation(),
            chassisToCamera.applyReverse(positions[i]));
        expectEq(trajectory.waypoints[i].pose.getRotation(), Orientation(0, 0, 0));
    }
    for (float time : {0.0f, 1.25f, 2.5f, 3.75f, 5.0f, 10.0f})
    {
        expectEq(trajectory.atTime(time).getRotation(), Orientation(0, 0, 0));
    }
    expectStaticEq(trajectory.atTime(5.0f), trajectory.waypoints.back().pose);
}

TEST(Trajectory6d, xyz_timing_adapts_to_position_count_and_total_duration)
{
    const std::array positions{
        Position(0, 0, 0),
        Position(1, 0, 0),
        Position(2, 0, 0),
        Position(3, 0, 0),
        Position(4, 0, 0)};
    for (float duration : {1.0f, 4.0f, 7.3f})
    {
        const auto trajectory = Trajectory6D<positions.size()>::fromPositions(positions, duration);
        EXPECT_FLOAT_EQ(trajectory.waypoints.front().time, 0.0f);
        EXPECT_FLOAT_EQ(trajectory.waypoints.back().time, duration);
        for (size_t i = 1; i < positions.size(); ++i)
        {
            EXPECT_NEAR(
                trajectory.waypoints[i].time - trajectory.waypoints[i - 1].time,
                duration / (positions.size() - 1),
                EPS);
        }
    }
}

TEST(Trajectory6d, single_xyz_position_holds_for_requested_duration)
{
    const std::array positions{Position(0.5f, 0.1f, 0.6f)};
    const auto trajectory = Trajectory6D<1>::fromPositions(positions, 4.0f);
    EXPECT_FLOAT_EQ(trajectory.waypoints.front().time, 4.0f);
    for (float time : {0.0f, 2.0f, 4.0f, 5.0f})
    {
        expectStaticEq(trajectory.atTime(time), Transform(0.5f, 0.1f, 0.6f, 0, 0, 0));
    }
}

TEST(Trajectory6d, in_place_xyz_population_matches_factory_and_overwrites_previous_capture)
{
    std::array positions{Position(0.3f, 0, 0.5f), Position(0.5f, 0.1f, 0.6f)};
    Trajectory6D<2> trajectory;
    for (float yaw : {0.0f, 0.7f, -0.7f})
    {
        const Transform chassisToCamera(0.1f, 0.2f, 0.3f, 0.1f, 0.2f, yaw);
        trajectory.setFromPositions(positions, 4.0f, chassisToCamera);
        const auto expected = Trajectory6D<2>::fromPositions(positions, 4.0f, chassisToCamera);
        for (size_t i = 0; i < positions.size(); ++i)
        {
            expectEq(trajectory.waypoints[i].pose, expected.waypoints[i].pose);
            EXPECT_FLOAT_EQ(trajectory.waypoints[i].time, expected.waypoints[i].time);
        }
        positions.front() = Position(0.4f, 0.1f, 0.6f);
    }
}

TEST(Trajectory6d, in_place_xyz_population_supports_67_points_in_persistent_storage)
{
    static Trajectory6D<67> trajectory;
    static std::array<Position, 67> positions;
    const Transform chassisToCamera(0.1f, 0.2f, 0.3f, 0.1f, 0.2f, 0.7f);
    for (size_t i = 0; i < positions.size(); ++i)
    {
        positions[i] = Position(0.7f, -0.05f, i * 0.005f);
    }
    trajectory.setFromPositions(positions, 4.0f, chassisToCamera);
    for (size_t i = 0; i < positions.size(); ++i)
    {
        expectEq(
            trajectory.waypoints[i].pose.getTranslation(),
            chassisToCamera.applyReverse(positions[i]));
        expectEq(trajectory.waypoints[i].pose.getRotation(), Orientation(0, 0, 0));
        EXPECT_FLOAT_EQ(trajectory.waypoints[i].time, 4.0f * (static_cast<float>(i) / 66));
    }
    EXPECT_FLOAT_EQ(trajectory.waypoints.back().time, 4.0f);
}

TEST(Trajectory6d, tangents_generate_right_handed_orthonormal_tool_frames_without_translation)
{
    const std::array positions{Position(0.4f, 0, 0.2f), Position(0.5f, 0, 0.3f)};
    const std::array tangents{Vector(0.9824f, -0.1215f, 0.1418f), Vector(3, 4, 5)};
    const Transform translatedFrame(10, -4, 3, 0.1f, -0.2f, 0.3f);
    const Transform untranslatedFrame(0, 0, 0, 0.1f, -0.2f, 0.3f);
    Trajectory6D<2> trajectory, untranslatedTrajectory;
    trajectory.setFromPositionsAndTangents(positions, tangents, 4.0f, translatedFrame);
    untranslatedTrajectory
        .setFromPositionsAndTangents(positions, tangents, 4.0f, untranslatedFrame);

    for (size_t i = 0; i < positions.size(); ++i)
    {
        const auto& rotation = trajectory.waypoints[i].pose.getRotation().matrix();
        const Vector x = rotation * Vector(1, 0, 0);
        const Vector y = rotation * Vector(0, 1, 0);
        const Vector z = rotation * Vector(0, 0, 1);
        const Vector tangent = translatedFrame.applyReverse(tangents[i]).normalize();
        expectEq(y, tangent);
        EXPECT_NEAR(x.dot(tangent), 0, EPS);
        EXPECT_NEAR(z.dot(tangent), 0, EPS);
        EXPECT_NEAR(x.dot(z), 0, EPS);
        EXPECT_NEAR(x.magnitude(), 1, EPS);
        EXPECT_NEAR(y.magnitude(), 1, EPS);
        EXPECT_NEAR(z.magnitude(), 1, EPS);
        expectEq(x.cross(y), z);
        expectEq(
            trajectory.waypoints[i].pose.getRotation(),
            untranslatedTrajectory.waypoints[i].pose.getRotation());
        expectEq(
            trajectory.waypoints[i].pose.getTranslation(),
            translatedFrame.applyReverse(positions[i]));
        EXPECT_FLOAT_EQ(trajectory.waypoints[i].time, i * 4.0f);
    }
}

TEST(Trajectory6d, rdf_tangent_uses_mount_rotation_and_not_camera_position)
{
    using namespace aruwsrc::engineer::algorithms;
    const std::array positions{Position(-0.0369f, 0.0636f, 0.4629f)};
    const std::array tangents{Vector(0.9824f, -0.1215f, 0.1418f)};
    const Transform chassisToOptical = EngineerTransforms::getHypotheticalChassisToTurretYaw(0.0f)
                                           .composeStatic(TURRET_YAW_TO_REALSENSE)
                                           .composeStatic(REALSENSE_MOUNT_TO_OPTICAL);
    Trajectory6D<1> trajectory;
    trajectory.setFromPositionsAndTangents(positions, tangents, 4.0f, chassisToOptical);
    const auto& rotation = trajectory.waypoints.front().pose.getRotation().matrix();
    // Optical RDF -> FLU, then -90-degree mount roll: (tx, ty, tz) -> (tz, -ty, tx).
    const Vector expectedTangent = Vector(0.1418f, 0.1215f, 0.9824f).normalize();
    expectEq(rotation * Vector(0, 1, 0), expectedTangent);
    EXPECT_NEAR((rotation * Vector(1, 0, 0)).dot(expectedTangent), 0, EPS);
    EXPECT_FLOAT_EQ(trajectory.waypoints.front().time, 4.0f);
}

TEST(Trajectory6d, tangent_frames_handle_forward_parallel_zero_and_nonfinite_tangents)
{
    const std::array<Position, 4> positions{};
    const std::array tangents{
        Vector(0, 1, 0),
        Vector(1, 0, 0),
        Vector(0, 0, 0),
        Vector(std::numeric_limits<float>::quiet_NaN(), 0, 0)};
    Trajectory6D<4> trajectory;
    trajectory.setFromPositionsAndTangents(positions, tangents, 3.0f);
    expectEq(trajectory.waypoints.front().pose.getRotation(), Orientation(0, 0, 0));
    const auto& forwardRotation = trajectory.waypoints[1].pose.getRotation().matrix();
    const Vector x = forwardRotation * Vector(1, 0, 0);
    const Vector y = forwardRotation * Vector(0, 1, 0);
    const Vector z = forwardRotation * Vector(0, 0, 1);
    expectEq(y, Vector(1, 0, 0));
    EXPECT_NEAR(x.dot(y), 0, EPS);
    EXPECT_NEAR(x.magnitude(), 1, EPS);
    expectEq(x.cross(y), z);
    for (size_t i : {2, 3})
    {
        expectEq(
            trajectory.waypoints[i].pose.getRotation(),
            trajectory.waypoints[1].pose.getRotation());
    }
    // An invalid first tangent uses identity rather than an undefined orientation.
    const std::array invalid{Vector(0, 0, 0)};
    const std::array origin{Position(0, 0, 0)};
    Trajectory6D<1> invalidTrajectory;
    invalidTrajectory.setFromPositionsAndTangents(origin, invalid, 1.0f);
    expectEq(invalidTrajectory.waypoints.front().pose.getRotation(), Orientation(0, 0, 0));
}

TEST(Trajectory6d, complete_tool_frames_map_normal_binormal_tangent_to_xyz)
{
    const std::array positions{
        Position(-0.0302f, 0.0061f, 0.3474f),
        Position(0.0162f, -0.0028f, 0.3377f)};
    const std::array normals{
        Vector(-0.0299f, 0.0044f, 0.9995f),
        Vector(0.5284f, -0.1040f, 0.8426f)};
    const std::array binormals{
        Vector(-0.1442f, -0.9896f, 0.0000f),
        Vector(0.0981f, -0.9783f, -0.1823f)};
    const std::array tangents{
        Vector(0.9891f, -0.1441f, 0.0302f),
        Vector(0.8433f, 0.1790f, -0.5068f)};
    const Transform translatedFrame(50, -100, 25, 0.1f, -0.2f, 0.3f);
    const Transform untranslatedFrame(0, 0, 0, 0.1f, -0.2f, 0.3f);
    Trajectory6D<2> trajectory, untranslatedTrajectory;
    trajectory.setFromPositionsAndToolFrames(
        positions,
        normals,
        binormals,
        tangents,
        8.0f,
        translatedFrame);
    untranslatedTrajectory.setFromPositionsAndToolFrames(
        positions,
        normals,
        binormals,
        tangents,
        8.0f,
        untranslatedFrame);
    for (size_t i = 0; i < positions.size(); ++i)
    {
        const auto& rotation = trajectory.waypoints[i].pose.getRotation().matrix();
        const Vector x = rotation * Vector(1, 0, 0);
        const Vector y = rotation * Vector(0, 1, 0);
        const Vector z = rotation * Vector(0, 0, 1);
        expectEq(x, translatedFrame.applyReverse(normals[i]).normalize());
        // Input frame components are rounded to four decimal places.
        expectEq(y, translatedFrame.applyReverse(binormals[i]).normalize(), 3E-4f);
        expectEq(z, translatedFrame.applyReverse(tangents[i]).normalize(), 3E-4f);
        EXPECT_NEAR(x.dot(y), 0, EPS);
        EXPECT_NEAR(y.dot(z), 0, EPS);
        EXPECT_NEAR(z.dot(x), 0, EPS);
        EXPECT_NEAR(x.magnitude(), 1, EPS);
        EXPECT_NEAR(y.magnitude(), 1, EPS);
        EXPECT_NEAR(z.magnitude(), 1, EPS);
        expectEq(x.cross(y), z);
        expectEq(
            trajectory.waypoints[i].pose.getRotation(),
            untranslatedTrajectory.waypoints[i].pose.getRotation());
        expectEq(
            trajectory.waypoints[i].pose.getTranslation(),
            translatedFrame.applyReverse(positions[i]));
        EXPECT_FLOAT_EQ(trajectory.waypoints[i].time, i * 8.0f);
    }
}

TEST(Trajectory6d, complete_rdf_frame_respects_mount_rotation_and_uses_normal_as_approach)
{
    using namespace aruwsrc::engineer::algorithms;
    const std::array positions{Position(0, 0, 0.5f)};
    // With -90-degree mount roll, these RDF axes map to chassis +X, +Y, and +Z respectively.
    const std::array normals{Vector(0, 0, 1)};
    const std::array binormals{Vector(0, -1, 0)};
    const std::array tangents{Vector(1, 0, 0)};
    const Transform chassisToOptical = EngineerTransforms::getHypotheticalChassisToTurretYaw(0.0f)
                                           .composeStatic(TURRET_YAW_TO_REALSENSE)
                                           .composeStatic(REALSENSE_MOUNT_TO_OPTICAL);
    Trajectory6D<1> trajectory;
    trajectory.setFromPositionsAndToolFrames(
        positions,
        normals,
        binormals,
        tangents,
        8.0f,
        chassisToOptical);
    expectEq(trajectory.atTime(0.0f).getRotation(), Orientation(0, 0, 0));
    expectEq(
        trajectory.waypoints.front().pose.getTranslation(),
        chassisToOptical.applyReverse(positions.front()));
    EXPECT_FLOAT_EQ(trajectory.waypoints.front().time, 8.0f);
}

TEST(Trajectory6d, complete_tool_frames_handle_invalid_and_left_handed_input)
{
    const std::array<Position, 5> positions{};
    const std::array normals{
        Vector(0, 1, 0),
        Vector(0, 0, 0),
        Vector(1, 0, 0),
        Vector(1, 0, 0),
        Vector(std::numeric_limits<float>::quiet_NaN(), 0, 0)};
    const std::array binormals{
        Vector(0, 0, 1),
        Vector(0, 1, 0),
        Vector(1, 0, 0),
        Vector(0, 1, 0),
        Vector(0, 1, 0)};
    const std::array tangents{
        Vector(1, 0, 0),
        Vector(0, 0, 1),
        Vector(0, 0, 1),
        Vector(0, 0, -1),
        Vector(0, 0, 1)};
    Trajectory6D<5> trajectory;
    trajectory.setFromPositionsAndToolFrames(positions, normals, binormals, tangents, 4.0f);
    const auto& firstRotation = trajectory.waypoints.front().pose.getRotation();
    expectEq(firstRotation.matrix() * Vector(1, 0, 0), Vector(0, 1, 0));
    for (size_t i = 1; i < positions.size(); ++i)
    {
        expectEq(trajectory.waypoints[i].pose.getRotation(), firstRotation);
        EXPECT_FLOAT_EQ(trajectory.waypoints[i].time, i);
    }
}

TEST(Trajectory6d, realsense_rdf_axes_convert_to_forward_left_up)
{
    using aruwsrc::engineer::algorithms::REALSENSE_MOUNT_TO_OPTICAL;
    expectEq(REALSENSE_MOUNT_TO_OPTICAL.applyReverse(Position(1, 0, 0)), Position(0, -1, 0));
    expectEq(REALSENSE_MOUNT_TO_OPTICAL.applyReverse(Position(0, 1, 0)), Position(0, 0, -1));
    expectEq(REALSENSE_MOUNT_TO_OPTICAL.applyReverse(Position(0, 0, 1)), Position(1, 0, 0));
    expectEq(
        REALSENSE_MOUNT_TO_OPTICAL.applyReverse(Position(0.08856f, 0.1048f, 0.63808f)),
        Position(0.63808f, -0.08856f, -0.1048f));
}

TEST(Trajectory6d, realsense_negative_90_degree_roll_mount_maps_rdf_axes_into_turret_yaw)
{
    using namespace aruwsrc::engineer::algorithms;
    expectEq(TURRET_YAW_TO_REALSENSE.getRotation(), Orientation(-M_PI_2, 0, 0));
    const Transform turretYawToOptical =
        TURRET_YAW_TO_REALSENSE.composeStatic(REALSENSE_MOUNT_TO_OPTICAL);
    const Position origin = TURRET_YAW_TO_REALSENSE.getTranslation();

    // With -90 degree mount roll: camera right is turret up, down is right, forward is forward.
    expectEq(turretYawToOptical.applyReverse(Position(1, 0, 0)), origin + Vector(0, 0, 1));
    expectEq(turretYawToOptical.applyReverse(Position(0, 1, 0)), origin + Vector(0, -1, 0));
    expectEq(turretYawToOptical.applyReverse(Position(0, 0, 1)), origin + Vector(1, 0, 0));
}

TEST(Trajectory6d, rdf_positions_use_zero_yaw_mount_calibration_without_rotating_end_effector)
{
    using namespace aruwsrc::engineer::algorithms;
    const std::array rdfPositions{
        Position(0.08856f, 0.1048f, 0.63808f),
        Position(0.0691f, -0.16283f, 0.54165f)};
    const Transform chassisToMount =
        EngineerTransforms::getHypotheticalChassisToTurretYaw(0.0f).composeStatic(
            TURRET_YAW_TO_REALSENSE);
    Trajectory6D<2> trajectory;
    trajectory.setFromPositions(
        rdfPositions,
        4.0f,
        chassisToMount.composeStatic(REALSENSE_MOUNT_TO_OPTICAL));

    for (size_t i = 0; i < rdfPositions.size(); ++i)
    {
        const Position& rdf = rdfPositions[i];
        expectEq(
            trajectory.waypoints[i].pose.getTranslation(),
            chassisToMount.applyReverse(Position(rdf.z(), -rdf.x(), -rdf.y())));
        expectEq(trajectory.waypoints[i].pose.getRotation(), Orientation(0, 0, 0));
    }
    expectEq(trajectory.atTime(2.0f).getRotation(), Orientation(0, 0, 0));
    EXPECT_FLOAT_EQ(trajectory.waypoints.back().time, 4.0f);
}

TEST(Trajectory6d, negate_roll_preserves_pitch_yaw_positions_and_waypoint_times)
{
    const Trajectory6D<3> original{
        {{{.pose = Transform(1, 2, 3, 0.7f, 0.2f, -0.4f), .time = 0.0f},
          {.pose = Transform(4, 5, 6, -0.5f, -0.3f, 0.6f), .time = 2.0f},
          {.pose = Transform(7, 8, 9, 0, 0.4f, -0.8f), .time = 4.0f}}}};
    for (float time : {-1.0f, 0.0f, 0.5f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f})
    {
        const Transform normal = original.atTime(time);
        const Transform flipped = original.atTime(time, true);
        const auto& before = normal.getRotation();
        const auto& after = flipped.getRotation();
        EXPECT_NEAR(after.roll(), -before.roll(), EPS);
        EXPECT_NEAR(after.pitch(), before.pitch(), EPS);
        EXPECT_NEAR(after.yaw(), before.yaw(), EPS);
        expectEq(flipped.getTranslation(), normal.getTranslation());
        // Roll is about tool +X, so mirroring roll must not change the approach axis.
        expectEq(after.matrix() * Vector(1, 0, 0), before.matrix() * Vector(1, 0, 0));
    }
    EXPECT_FLOAT_EQ(original.waypoints.front().time, 0.0f);
    EXPECT_FLOAT_EQ(original.waypoints.back().time, 4.0f);
    expectStaticEq(original.waypoints.front().pose, Transform(1, 2, 3, 0.7f, 0.2f, -0.4f));
    expectStaticEq(original.waypoints.back().pose, Transform(7, 8, 9, 0, 0.4f, -0.8f));
}

TEST(Trajectory6d, negate_roll_is_applied_after_rdf_tangent_orientation_generation)
{
    using namespace aruwsrc::engineer::algorithms;
    const std::array positions{
        Position(-0.0302f, 0.0061f, 0.3474f),
        Position(0.2131f, 0.0110f, 0.3562f)};
    const std::array tangents{
        Vector(0.9891f, -0.1441f, 0.0302f),
        Vector(0.9743f, 0.1502f, 0.1677f)};
    const Transform chassisToOptical = EngineerTransforms::getHypotheticalChassisToTurretYaw(0.0f)
                                           .composeStatic(TURRET_YAW_TO_REALSENSE)
                                           .composeStatic(REALSENSE_MOUNT_TO_OPTICAL);
    Trajectory6D<2> original;
    original.setFromPositionsAndTangents(positions, tangents, 4.0f, chassisToOptical);
    for (float time : {0.0f, 0.7f, 2.0f, 3.2f, 4.0f, 5.0f})
    {
        const Transform normal = original.atTime(time);
        const Transform flipped = original.atTime(time, true);
        const auto& before = normal.getRotation();
        const auto& after = flipped.getRotation();
        EXPECT_NEAR(after.roll(), -before.roll(), EPS);
        EXPECT_NEAR(after.pitch(), before.pitch(), EPS);
        EXPECT_NEAR(after.yaw(), before.yaw(), EPS);
        expectEq(flipped.getTranslation(), normal.getTranslation());
    }
}

TEST(Trajectory6d, single_waypoint_roll_inversion_applies_at_all_sample_times)
{
    const Trajectory6D<1> trajectory{
        {{{.pose = Transform(0.5f, 0.1f, 0.6f, 0.7f, 0.2f, -0.3f), .time = 4.0f}}}};
    for (float time : {-1.0f, 0.0f, 2.0f, 4.0f, 5.0f})
    {
        expectStaticEq(
            trajectory.atTime(time, true),
            Transform(0.5f, 0.1f, 0.6f, -0.7f, 0.2f, -0.3f));
    }
}

TEST(Trajectory6d, transformed_copy_rotates_and_translates_poses_without_changing_times_or_input)
{
    const Trajectory6D<2> cameraTrajectory{
        {{{.pose = Transform(1, 0, 0, 0.1f, 0, 0), .time = 1.0f},
          {.pose = Transform(2, 0, 0, 0.3f, 0, 0), .time = 3.0f}}}};
    const Transform chassisToCamera(0.2f, 0.3f, 0.4f, 0, 0, M_PI_2);

    const auto chassisTrajectory = cameraTrajectory.transformedBy(chassisToCamera);

    expectStaticEq(
        chassisTrajectory.waypoints.front().pose,
        Transform(0.2f, 1.3f, 0.4f, 0.1f, 0, M_PI_2));
    expectStaticEq(
        chassisTrajectory.waypoints.back().pose,
        Transform(0.2f, 2.3f, 0.4f, 0.3f, 0, M_PI_2));
    EXPECT_FLOAT_EQ(chassisTrajectory.waypoints.front().time, 1.0f);
    EXPECT_FLOAT_EQ(chassisTrajectory.waypoints.back().time, 3.0f);
    expectStaticEq(cameraTrajectory.waypoints.front().pose, Transform(1, 0, 0, 0.1f, 0, 0));
    expectStaticEq(cameraTrajectory.waypoints.back().pose, Transform(2, 0, 0, 0.3f, 0, 0));
    expectStaticEq(
        chassisTrajectory.atTime(2.0f),
        chassisToCamera.composeStatic(cameraTrajectory.atTime(2.0f)));
}

TEST(Trajectory6d, three_waypoints_interpolate_each_segment_and_shared_endpoint)
{
    Trajectory6D<3> trajectory{
        {{{.pose = Transform(0, 0, 0, 0, 0, 0), .time = 0.0f},
          {.pose = Transform(0.5f, 0.1f, 0.6f, 0, 0, 0), .time = 4.0f},
          {.pose = Transform(0.5f, 0.1f, 0.5f, 0, 0, 0), .time = 6.0f}}}};

    expectEq(trajectory.atTime(2.0f), Transform(0.25f, 0.05f, 0.3f, 0, 0, 0));
    expectEq(trajectory.atTime(4.0f), trajectory.waypoints[1].pose);
    expectEq(trajectory.atTime(5.0f), Transform(0.5f, 0.1f, 0.55f, 0, 0, 0));
    expectEq(trajectory.atTime(6.002f), trajectory.waypoints.back().pose);
}

namespace
{
class TestTrajectoryIKCommand : public TrajectoryIKCommand<2>
{
public:
    using TrajectoryIKCommand<2>::TrajectoryIKCommand;
    const Transform& getDesiredPose() const { return baseToFollowerDesired; }
};

class TrajectoryIKCommandTest : public Test
{
protected:
    void SetUp() override
    {
        for (auto* motor : {&yawMotor, &pitchMotor, &extensionMotor, &wrist1, &wrist2, &wrist3})
        {
            ON_CALL(*motor, isMotorOnline()).WillByDefault(Return(true));
            ON_CALL(*motor->getEncoder(), getPosition())
                .WillByDefault(Return(tap::algorithms::Angle(0)));
        }
        ON_CALL(wristEncoder, isOnline()).WillByDefault(Return(true));
        ON_CALL(wristEncoder, getPosition()).WillByDefault(Return(tap::algorithms::Angle(0)));
        clock.time = 1000;
    }

    tap::arch::clock::ClockStub clock;
    tap::Drivers drivers;
    NiceMock<tap::mock::MotorInterfaceMock> yawMotor, pitchMotor, extensionMotor;
    NiceMock<tap::mock::MotorInterfaceMock> wrist1, wrist2, wrist3;
    NiceMock<tap::mock::EncoderInterfaceMock> wristEncoder;
    const aruwsrc::control::turret::TurretMotorConfig motorConfig{
        .startAngle = 0,
        .startEncoderValue = 0,
        .minAngle = -M_PI,
        .maxAngle = M_PI,
        .limitMotorAngles = false};
    aruwsrc::control::turret::TurretMotor yaw{&yawMotor, motorConfig};
    aruwsrc::control::turret::TurretMotor pitch{&pitchMotor, motorConfig};
    aruwsrc::control::turret::TurretSubsystem turret{&drivers, pitch, yaw, nullptr};
    aruwsrc::control::joint::JointSubsystem extension{
        &drivers,
        extensionMotor,
        {.lowerBound = 0, .upperBound = 1, .posPidConfig = {}, .maxOutput = 0}};
    aruwsrc::engineer::wrist::WristSubsystem wrist{
        &drivers,
        wrist1,
        wrist2,
        wrist3,
        wristEncoder,
        {.theta1PidConfig = {},
         .theta2PidConfig = {},
         .theta3PidConfig = {},
         .theta2Min = -M_PI,
         .theta2Max = M_PI,
         .maxMotorDesiredOutput = 0}};
    aruwsrc::control::turret::algorithms::ChassisFrameTurretController<Axis::YAW> yawController{
        yaw,
        {}};
    aruwsrc::control::turret::algorithms::ChassisFrameTurretController<Axis::PITCH> pitchController{
        pitch,
        {}};
    Transform identity;
    Trajectory6D<2> trajectory{
        {{{.pose = Transform(0.3f, 0, 0.5f, 0, 0, 0), .time = 0.0f},
          {.pose = Transform(0.5f, 0.1f, 0.5f, 0, 0, 0), .time = 2.0f}}}};
    TestTrajectoryIKCommand command{
        identity,
        identity,
        turret,
        extension,
        wrist,
        yawController,
        pitchController,
        trajectory};
    TestTrajectoryIKCommand heldCommand{
        identity,
        identity,
        turret,
        extension,
        wrist,
        yawController,
        pitchController,
        trajectory,
        true};
};

TEST_F(TrajectoryIKCommandTest, initializes_controllers_and_starts_at_first_pose)
{
    command.initialize();
    EXPECT_EQ(&yawController, yaw.getTurretController());
    EXPECT_EQ(&pitchController, pitch.getTurretController());
    expectEq(command.getDesiredPose(), trajectory.waypoints.front().pose);
}

TEST_F(TrajectoryIKCommandTest, roll_inversion_applies_during_initialization_and_playback)
{
    trajectory.waypoints.front().pose.updateRotation(0.7f, 0.2f, 0.3f);
    trajectory.waypoints.back().pose.updateRotation(-0.5f, -0.3f, -0.7f);
    TestTrajectoryIKCommand flippedCommand{
        identity,
        identity,
        turret,
        extension,
        wrist,
        yawController,
        pitchController,
        trajectory,
        true,
        true};
    flippedCommand.initialize();
    expectStaticEq(flippedCommand.getDesiredPose(), trajectory.atTime(0.0f, true));
    clock.time += 1000;
    flippedCommand.updateBaseToFollowerDesired();
    expectStaticEq(flippedCommand.getDesiredPose(), trajectory.atTime(1.0f, true));
    const auto normalPose = trajectory.atTime(1.0f);
    const auto& flippedPose = flippedCommand.getDesiredPose();
    EXPECT_NEAR(flippedPose.getRotation().roll(), -normalPose.getRotation().roll(), EPS);
    EXPECT_NEAR(flippedPose.getRotation().pitch(), normalPose.getRotation().pitch(), EPS);
    EXPECT_NEAR(flippedPose.getRotation().yaw(), normalPose.getRotation().yaw(), EPS);
    expectEq(flippedPose.getTranslation(), normalPose.getTranslation());
}

TEST_F(TrajectoryIKCommandTest, encoder_start_pose_does_not_step_yaw_when_imu_reference_differs)
{
    NiceMock<tap::mock::Odometry2DInterfaceMock> odometry;
    NiceMock<tap::mock::AbstractImuMock> chassisImu, turretImu;
    aruwsrc::engineer::algorithms::EngineerTransforms
        transforms(odometry, chassisImu, turret, turretImu, extension, wrist, extension);

    // The world/IMU heading need not match the encoder zero. Chassis-relative FK must not read it.
    ON_CALL(turretImu, getYaw()).WillByDefault(Return(2.0f));
    EXPECT_CALL(turretImu, getYaw()).Times(0);
    EXPECT_CALL(turretImu, getPitch()).Times(0);

    for (float measuredYaw : {0.0f, 0.7f, -0.7f, 3.13f, -3.13f})
    {
        ON_CALL(*yawMotor.getEncoder(), getPosition())
            .WillByDefault(Return(tap::algorithms::Angle(measuredYaw)));
        ON_CALL(*pitchMotor.getEncoder(), getPosition())
            .WillByDefault(Return(tap::algorithms::Angle(-0.2f)));
        ON_CALL(*extensionMotor.getEncoder(), getPosition())
            .WillByDefault(Return(tap::algorithms::Angle(0.2f)));
        yaw.updateMotorAngle();
        pitch.updateMotorAngle();

        trajectory.waypoints.front().pose = transforms.getChassisToEndEffector();
        command.initialize();
        command.execute();

        EXPECT_NEAR(
            yawController.getSetpoint().minDifference(tap::algorithms::Angle(measuredYaw)),
            0,
            EPS);
        EXPECT_NEAR(
            pitchController.getSetpoint().minDifference(tap::algorithms::Angle(-0.2f)),
            0,
            EPS);
    }
}

TEST_F(TrajectoryIKCommandTest, camera_trajectory_uses_encoder_yaw_and_freezes_until_recaptured)
{
    using namespace aruwsrc::engineer::algorithms;
    NiceMock<tap::mock::Odometry2DInterfaceMock> odometry;
    NiceMock<tap::mock::AbstractImuMock> chassisImu, turretImu;
    EngineerTransforms
        transforms(odometry, chassisImu, turret, turretImu, extension, wrist, extension);
    const Trajectory6D<2> cameraTrajectory = trajectory;
    EXPECT_CALL(turretImu, getYaw()).Times(0);
    EXPECT_CALL(turretImu, getPitch()).Times(0);

    for (float measuredYaw : {0.0f, 0.7f, -0.7f, 3.13f, -3.13f})
    {
        ON_CALL(*yawMotor.getEncoder(), getPosition())
            .WillByDefault(Return(tap::algorithms::Angle(measuredYaw)));
        yaw.updateMotorAngle();
        const Transform expectedChassisToCamera =
            Transform(CHASSIS_TO_TURRET_YAW_POS, Orientation(0, 0, measuredYaw))
                .composeStatic(TURRET_YAW_TO_REALSENSE);
        expectStaticEq(transforms.getChassisToRealsense(), expectedChassisToCamera);
        trajectory = cameraTrajectory.transformedBy(transforms.getChassisToRealsense());
        command.initialize();
        expectStaticEq(
            command.getDesiredPose(),
            expectedChassisToCamera.composeStatic(cameraTrajectory.waypoints.front().pose));

        // Camera motion after capture must not drag the trajectory around with it.
        ON_CALL(*yawMotor.getEncoder(), getPosition())
            .WillByDefault(Return(tap::algorithms::Angle(measuredYaw + 0.2f)));
        yaw.updateMotorAngle();
        clock.time += 1000;
        command.updateBaseToFollowerDesired();
        expectStaticEq(
            command.getDesiredPose(),
            expectedChassisToCamera.composeStatic(cameraTrajectory.atTime(1.0f)));
    }
}

TEST_F(TrajectoryIKCommandTest, xyz_command_finishes_at_total_time_with_zero_chassis_orientation)
{
    const std::array positions{Position(0.3f, 0, 0.5f), Position(0.5f, 0.1f, 0.6f)};
    const Transform chassisToCamera(0.1f, 0.1f, 0.2f, 0.1f, 0.2f, 0.3f);
    trajectory = Trajectory6D<2>::fromPositions(positions, 5.0f, chassisToCamera);
    command.initialize();
    clock.time += 2500;
    command.execute();
    // Readback includes the wrist compensation performed by IK, not just the input orientation.
    expectEq(command.getDesiredPose().getRotation(), Orientation(0, 0, 0));
    EXPECT_FALSE(command.isFinished());
    clock.time = 5999;
    EXPECT_FALSE(command.isFinished());
    clock.time = 6000;
    EXPECT_TRUE(command.isFinished());
    command.updateBaseToFollowerDesired();
    expectEq(command.getDesiredPose().getRotation(), Orientation(0, 0, 0));
    expectEq(
        command.getDesiredPose().getTranslation(),
        chassisToCamera.applyReverse(positions.back()));
}

TEST_F(TrajectoryIKCommandTest, finishes_at_endpoint_and_samples_safely_after_overrun)
{
    command.initialize();
    clock.time = 2999;
    EXPECT_FALSE(command.isFinished());
    clock.time = 3000;
    EXPECT_TRUE(command.isFinished());
    clock.time = 3002;
    command.updateBaseToFollowerDesired();
    expectEq(command.getDesiredPose(), trajectory.waypoints.back().pose);
}

TEST_F(TrajectoryIKCommandTest, held_command_does_not_finish_or_restart_and_can_be_reinitialized)
{
    heldCommand.initialize();
    clock.time = 10000;
    EXPECT_FALSE(heldCommand.isFinished());
    heldCommand.updateBaseToFollowerDesired();
    expectEq(heldCommand.getDesiredPose(), trajectory.waypoints.back().pose);

    heldCommand.initialize();
    expectEq(heldCommand.getDesiredPose(), trajectory.waypoints.front().pose);
    clock.time = 11000;
    heldCommand.updateBaseToFollowerDesired();
    expectEq(heldCommand.getDesiredPose(), trajectory.atTime(1.0f));
}

TEST_F(TrajectoryIKCommandTest, requires_all_motors_online)
{
    EXPECT_TRUE(command.isReady());
    ON_CALL(extensionMotor, isMotorOnline()).WillByDefault(Return(false));
    EXPECT_FALSE(command.isReady());
}

TEST_F(TrajectoryIKCommandTest, switch_release_stops_outputs_and_holds_measured_joint_positions)
{
    extension.setSetpoint(0.7f);
    wrist.setSetpointTheta1(0.2f);
    wrist.setSetpointTheta2(0.3f);
    wrist.setSetpointTheta3(0.4f);

    EXPECT_CALL(yawMotor, setDesiredOutput(0));
    EXPECT_CALL(pitchMotor, setDesiredOutput(0));
    // whileTrue trigger cancellation uses end(false), not end(true).
    heldCommand.end(false);
    extension.updateSetpoint();
    EXPECT_FLOAT_EQ(extension.getPosition(), extension.getSetpoint());
    EXPECT_FLOAT_EQ(wrist.getTheta1(), wrist.getSetpointTheta1());
    EXPECT_FLOAT_EQ(wrist.getTheta2(), wrist.getSetpointTheta2());
    EXPECT_FLOAT_EQ(wrist.getTheta3(), wrist.getSetpointTheta3());
}

TEST_F(TrajectoryIKCommandTest, switch_release_during_timed_trajectory_holds_measured_joints)
{
    command.initialize();
    clock.time += 500;
    extension.setSetpoint(0.7f);
    wrist.setSetpointTheta1(0.2f);
    wrist.setSetpointTheta2(0.3f);
    wrist.setSetpointTheta3(0.4f);
    EXPECT_CALL(yawMotor, setDesiredOutput(0));
    EXPECT_CALL(pitchMotor, setDesiredOutput(0));
    command.end(false);
    extension.updateSetpoint();
    EXPECT_FLOAT_EQ(extension.getPosition(), extension.getSetpoint());
    EXPECT_FLOAT_EQ(wrist.getTheta1(), wrist.getSetpointTheta1());
    EXPECT_FLOAT_EQ(wrist.getTheta2(), wrist.getSetpointTheta2());
    EXPECT_FLOAT_EQ(wrist.getTheta3(), wrist.getSetpointTheta3());
}

TEST_F(TrajectoryIKCommandTest, repeated_timed_trajectory_restarts_each_lap_and_never_finishes)
{
    tap::control::RepeatCommand repeat(&command);
    repeat.initialize();
    for (size_t lap = 0; lap < 3; ++lap)
    {
        clock.time += 2000;
        repeat.execute();
        EXPECT_TRUE(command.isFinished());
        EXPECT_FALSE(repeat.isFinished());
        clock.time += 2;
        repeat.execute();
        EXPECT_FALSE(command.isFinished());
        EXPECT_FALSE(repeat.isFinished());
    }
    repeat.end(false);
}
}  // namespace
