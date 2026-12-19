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
#ifndef VISION_TRAJECTORY_IK_COMMAND_HPP_
#define VISION_TRAJECTORY_IK_COMMAND_HPP_

#include "aruwsrc/communication/serial/vision_coprocessor.hpp"
#include "trajectory_ik_command.hpp"


using namespace aruwsrc::communication::serial;
using tap::arch::clock::getTimeMilliseconds;
using tap::algorithms::transforms::Position;
using tap::algorithms::transforms::Orientation;
using tap::algorithms::transforms::Transform;
using tap::algorithms::transforms::Vector;
using tap::algorithms::CMSISMat;

namespace aruwsrc::engineer::algorithms::inverse_kinematics
{

class VisionTrajectoryIKCommand : public AbstractIKCommand
{
public: 
    VisionTrajectoryIKCommand(
        const tap::algorithms::transforms::Transform& chassisToBase,
        const tap::algorithms::transforms::Transform& followerToEndEffector,
        aruwsrc::control::turret::TurretSubsystem& turret,
        aruwsrc::control::joint::JointSubsystem& extension,
        aruwsrc::engineer::wrist::WristSubsystem& wrist,
        aruwsrc::control::turret::algorithms::TurretAxisControllerInterface<
            tap::algorithms::transforms::Axis::YAW>& yawController,
        aruwsrc::control::turret::algorithms::TurretAxisControllerInterface<
            tap::algorithms::transforms::Axis::PITCH>& pitchController,
        aruwsrc::communication::serial::VisionCoprocessor& visionCoprocessor)
        : AbstractIKCommand(
              chassisToBase,
              followerToEndEffector,
              turret,
              extension,
              wrist,
              yawController,
              pitchController),
          visionCoprocessor(visionCoprocessor),
          poleWaypointData(visionCoprocessor.getLastPoleWaypointData()),
          trajectory(toTrajectory6D())
    {
    }

    void execute() override {
        VisionCoprocessor::PoleWaypointMessage lastPoleWaypointData = visionCoprocessor.getLastPoleWaypointData();
        if (std::fabs(getTimeMilliseconds() - lastPoleWaypointData.timestamp) < POLE_WAYPOINT_TIMEOUT_MS)
        {
            // only restart if no trajectory currently in progress
            if (trajectoryDone(tap::arch::clock::getTimeMilliseconds())) {
                poleWaypointData = lastPoleWaypointData;
                trajectory = toTrajectory6D();
            }
        }
        AbstractIKCommand::execute();
    }

    bool isFinished() const override {
        return false;
    }

    const char* getName() const override { return "Vision Trajectory IK Command"; }

    void updateBaseToFollowerDesired() override
    {
        uint32_t now = tap::arch::clock::getTimeMilliseconds();
        if (!trajectoryDone(now)) {
            baseToFollowerDesired = trajectory.atTime((now - startTime) / 1000.0f);
        }
    }


private:
    VisionCoprocessor& visionCoprocessor;
    VisionCoprocessor::PoleWaypointMessage poleWaypointData;
    Trajectory6D<VisionCoprocessor::MAX_POLE_WAYPOINTS> trajectory;

    Trajectory6D<VisionCoprocessor::MAX_POLE_WAYPOINTS> toTrajectory6D() {
        startTime = getTimeMilliseconds();

        std::array<Waypoint, VisionCoprocessor::MAX_POLE_WAYPOINTS> waypoints;
        for (size_t i = 0; i < poleWaypointData.numWaypoints; i++) {
            waypoints[i] = {waypointToTransform(poleWaypointData.waypoints[i]), i * PER_POSE_TIME};
        }
        return Trajectory6D<VisionCoprocessor::MAX_POLE_WAYPOINTS>(waypoints);
    }

    Transform waypointToTransform(const VisionCoprocessor::PoleWaypointData& wp) {
        Position translation = {wp.x, wp.y, wp.z};
        // get orientation from tangent and normal vectors
        Vector tangent = {wp.tx, wp.ty, wp.tz};
        Vector normal = {wp.nx, wp.ny, wp.nz};
        tangent = tangent.normalize();
        // ensure normal is orthogonal to tangent
        normal = (normal - tangent * normal.dot(tangent)).normalize();
        // gripper should rotate toward squiggle if outward normal vector
        Vector x = -normal; Vector z = tangent; Vector y = z.cross(x);
        CMSISMat<3, 3> rotation({
            x.x(), y.x(), z.x(),
            x.y(), y.y(), z.y(),
            x.z(), y.z(), z.z()});
        return Transform(translation, Orientation(rotation));
    }

    bool trajectoryDone(uint32_t now) {
        return (now - startTime) / 1000.0f < trajectory.getWaypoints().back().time;
    }

    static constexpr uint32_t POLE_WAYPOINT_TIMEOUT_MS = 1000;  // 1 second
    uint32_t startTime;
    bool runTrajectory = false;
};  // class VisionTrajectoryIKCommand

}  // namespace aruwsrc::engineer::algorithms::inverse_kinematics
#endif  // VISION_TRAJECTORY_IK_COMMAND_HPP_
