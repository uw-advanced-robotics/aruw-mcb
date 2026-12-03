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

#include "engineer_transforms.hpp"

#include "tap/communication/sensors/imu/abstract_imu.hpp"

#include "aruwsrc/control/joint/joint_subsystem.hpp"
#include "aruwsrc/control/turret/turret_subsystem.hpp"
#include "aruwsrc/robot/engineer/wrist/wrist_subsystem.hpp"

using namespace tap::algorithms::odometry;
using namespace tap::algorithms::transforms;

using aruwsrc::algorithms::PointMass;

namespace aruwsrc::engineer::algorithms
{
EngineerTransforms::EngineerTransforms(
    const tap::algorithms::odometry::Odometry2DInterface& chassisOdometry,
    const tap::communication::sensors::imu::AbstractIMU& chassisImu,
    const aruwsrc::control::turret::TurretSubsystem& turret,
    const tap::communication::sensors::imu::AbstractIMU& turretPitchImu,
    const aruwsrc::control::joint::JointSubsystem& extension,
    const aruwsrc::engineer::wrist::WristSubsystem& wrist,
    const aruwsrc::control::joint::JointSubsystem& cubeStorage)
    : chassisOdometry(chassisOdometry),
      chassisImu(chassisImu),
      turret(turret),
      turretPitchImu(turretPitchImu),
      extension(extension),
      wrist(wrist),
      cubeStorage(cubeStorage),
      worldToChassis(),
      chassisToWorld(),
      chassisToTurretYaw(getHypotheticalChassisToTurretYaw(0)),
      turretYawToTurretPitch(getHypotheticalTurretYawToTurretPitch(0)),
      turretPitchToExtension(getHypotheticalTurretPitchToExtension(0)),
      extensionToWrist(),
      cubeStoreFrameToCubeStoreCenter(),
      worldToTurretPitch(),
      worldToRealsense(),
      worldToEndEffector(),
      cubeStore1ToEndEffector(),
      cubeStore2ToEndEffector(),
      vtmGimbalToEndEffector(),
      endEffectorToCubeDist(),
      COMBeyondTurretPitch(
          {.mass = MASS_BETWEEN_TURRET_PITCH_AND_WRIST_ZERO_EXT.mass + MASS_BEYOND_WRIST.mass,
           .location = Position(0, 0, 0)}),  // overwritten each loop
      COMBeyondWrist(MASS_BEYOND_WRIST),     // only mass is kept, location is overwritten each loop
      COMCube(MASS_CUBE)
{
}

EngineerTransforms::Transform EngineerTransforms::getChassisToEndEffector() const
{
    const Transform chassisToYaw = getHypotheticalChassisToTurretYaw(
        turret.yawMotor.getChassisFrameMeasuredAngle().getWrappedValue());
    const Transform yawToPitch = getHypotheticalTurretYawToTurretPitch(
        turret.pitchMotor.getChassisFrameMeasuredAngle().getWrappedValue());
    const Transform pitchToExtension =
        getHypotheticalTurretPitchToExtension(extension.getPosition());
    const Transform extensionToMeasuredWrist(Position(0, 0, 0), wrist.getOrientation());

    return chassisToYaw.composeStatic(yawToPitch)
        .composeStatic(pitchToExtension)
        .composeStatic(extensionToMeasuredWrist)
        .composeStatic(WRIST_TO_END_EFFECTOR);
}

EngineerTransforms::Transform EngineerTransforms::getChassisToRealsense() const
{
    return getHypotheticalChassisToTurretYaw(
               turret.yawMotor.getChassisFrameMeasuredAngle().getWrappedValue())
        .composeStatic(TURRET_YAW_TO_REALSENSE);
}

void EngineerTransforms::updateTransforms()
{
    modm::Location2D chassisPose = chassisOdometry.getCurrentLocation2D();
    float tpRoll = turretPitchImu.getRoll();
    float tpPitch = turretPitchImu.getPitch();
    float tpYaw = turretPitchImu.getYaw();
    float extPos = extension.getPosition();

    // update joint transforms
    // worldToChassis.updateTranslation(chassisPose.getX(), chassisPose.getY(), 0.);
    worldToChassis.updateTranslation(0, 0, 0);
    // use odometry yaw because it likely filters more information than imu alone, but only for yaw
    worldToChassis.updateRotation(
        // chassisImu.getRoll(),
        // chassisImu.getPitch(),
        0,
        0,
        chassisPose.getOrientation());
    // worldToChassis.updateAngularVelocity(0., 0., chassisImu.getGz());

    chassisToWorld = worldToChassis.getInverse();

    chassisToTurretYaw.updateRotation(
        0,
        0,
        turret.yawMotor.getChassisFrameMeasuredAngle().getWrappedValue());
    turretYawToTurretPitch.updateRotation(0, tpPitch, 0);
    turretPitchToExtension = getHypotheticalTurretPitchToExtension(extPos);
    extensionToWrist.updateRotation(wrist.getOrientation());

    cubeStoreFrameToCubeStoreCenter.updateRotation(0, 0, cubeStorage.getPosition());

    Transform turretYawToExtension = turretYawToTurretPitch.composeStatic(turretPitchToExtension);
    Transform extensionToEndEffector = extensionToWrist.composeStatic(WRIST_TO_END_EFFECTOR);
    Transform turretYawToEndEffector = turretYawToExtension.composeStatic(extensionToEndEffector);

    // update requested transforms
    Transform worldToTurretYaw = worldToChassis.composeStatic(chassisToTurretYaw);
    worldToTurretYaw.updateRotation(
        tpRoll,  // could be either inherited or use turret imu, either works
        worldToTurretYaw.getPitch(),
        tpYaw);

    worldToTurretPitch = worldToTurretYaw.composeStatic(turretYawToTurretPitch);
    worldToTurretPitch.updateRotation(tpRoll, tpPitch, tpYaw);
    worldToTurretPitch.updateAngularVelocity(
        0,
        turret.pitchMotor.getChassisFrameVelocity(),
        turret.yawMotor
            .getChassisFrameVelocity());  // should be added to chassis angular velocity, but can't
                                          // use imu rn so need to expose it in odometry

    // get transform downstream of turret pitch from the finalized imu-oriented worldToTurretPitch
    // transform
    worldToExtension = worldToTurretPitch.composeStatic(turretPitchToExtension);
    Transform worldToWrist = worldToExtension.composeStatic(extensionToWrist);
    worldToEndEffector = worldToExtension.composeStatic(extensionToEndEffector);

    worldToRealsense = worldToTurretYaw.composeStatic(TURRET_YAW_TO_REALSENSE);

    Transform cubeStoreCenterToTurretYaw =
        TURRET_YAW_TO_CUBE_STORE_FRAME.composeStatic(cubeStoreFrameToCubeStoreCenter);
    Transform cubeStoreCenterToEndEffector =
        cubeStoreCenterToTurretYaw.composeStatic(turretYawToEndEffector);

    cubeStore1ToEndEffector =
        CUBE_STORE_1_TO_CUBE_STORE_CENTER.composeStatic(cubeStoreCenterToEndEffector);
    cubeStore2ToEndEffector =
        CUBE_STORE_2_TO_CUBE_STORE_CENTER.composeStatic(cubeStoreCenterToEndEffector);

    vtmGimbalToEndEffector = VTM_GIMBAL_TO_EXTENSION.composeStatic(extensionToEndEffector);
    endEffectorToCubeDist =
        turretYawToEndEffector.getInverse().composeStatic(TURRET_YAW_TO_CUBE_DIST);

    // COMs
    // TODO: tap should have a single operation for this
    COMCube.location = worldToEndEffector.getInverse().apply(MASS_CUBE.location);
    COMBeyondWrist.mass = MASS_BEYOND_WRIST.mass;
    COMBeyondWrist.location = worldToWrist.getInverse().apply(MASS_BEYOND_WRIST.location);

    // TODO: use pressure sensor as condition
    if (false) COMBeyondWrist = PointMass::merge(COMBeyondWrist, COMCube);

    PointMass COMBetweenTurretPitchAndWrist{
        .mass = MASS_BETWEEN_TURRET_PITCH_AND_WRIST_ZERO_EXT.mass,
        .location = worldToTurretPitch.getInverse().apply(
            MASS_BETWEEN_TURRET_PITCH_AND_WRIST_ZERO_EXT.location +
            Vector(extPos * EXT_TO_COM_POS_BETWEEN_TURRET_PITCH_AND_WRIST_SCALAR, 0, 0))};

    COMBeyondTurretPitch = PointMass::merge(COMBetweenTurretPitchAndWrist, COMBeyondWrist);
}

}  // namespace aruwsrc::engineer::algorithms
