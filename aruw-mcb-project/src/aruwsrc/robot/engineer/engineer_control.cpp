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

#if defined(TARGET_ENGINEER)
#include <memory>

#include "tap/communication/gpio/digital.hpp"
#include "tap/communication/sensors/encoder/can_encoder/can_encoder.hpp"
#include "tap/communication/sensors/limit_switch/limit_switch_interface.hpp"
#include "tap/control/command_composition_helper.hpp"
#include "tap/control/command_mapper.hpp"
#include "tap/control/command_scheduler.hpp"
#include "tap/control/instant_command.hpp"
#include "tap/control/remote_map_state.hpp"
#include "tap/control/sequential_command.hpp"
#include "tap/control/trigger.hpp"
#include "tap/control/trigger_helpers.hpp"

#include "aruwsrc/algorithms/odometry/otto_chassis_world_yaw_observer.hpp"
#include "aruwsrc/algorithms/odometry/three_deadwheel_kf_odometry_2d_subsystem.hpp"
#include "aruwsrc/communication/can/aruw_pressure_sensor.hpp"
#include "aruwsrc/communication/mcb-lite/motor/virtual_dji_motor.hpp"
#include "aruwsrc/communication/mcb-lite/motor/virtual_servo.hpp"
#include "aruwsrc/communication/mcb-lite/virtual_analog_sensor.hpp"
#include "aruwsrc/communication/mcb-lite/virtual_digital_limit_switch.hpp"
#include "aruwsrc/communication/sensors/beam_break/beam_break.hpp"
#include "aruwsrc/communication/sensors/current/acs712_current_sensor_config.hpp"
#include "aruwsrc/communication/sensors/encoder/lamprey_encoder.hpp"
#include "aruwsrc/communication/sensors/voltage/fake_voltage_sensor.hpp"
#include "aruwsrc/control/autotune/lamprey_autotune.hpp"
#include "aruwsrc/control/buzzer/buzzer_subsystem.hpp"
#include "aruwsrc/control/buzzer/note_sequence_command.hpp"
#include "aruwsrc/control/buzzer/note_sequences.hpp"
#include "aruwsrc/control/chassis/auto_nav_command.hpp"
#include "aruwsrc/control/chassis/chassis_autorotate_command.hpp"
#include "aruwsrc/control/chassis/chassis_drive_command.hpp"
#include "aruwsrc/control/chassis/x_drive_chassis_subsystem.hpp"
#include "aruwsrc/control/client-display/client_display_command.hpp"
#include "aruwsrc/control/client-display/client_display_subsystem.hpp"
#include "aruwsrc/control/client-display/indicators/pump_indicator.hpp"
#include "aruwsrc/control/cycle_state_command_mapping.hpp"
#include "aruwsrc/control/digital/digital_out_command.hpp"
#include "aruwsrc/control/digital/digital_out_subsystem.hpp"
#include "aruwsrc/control/digital/digital_out_toggle_command.hpp"
#include "aruwsrc/control/digital/dual_digital_out_subsystem.hpp"
#include "aruwsrc/control/governor/imu_calibrate_done_governor.hpp"
#include "aruwsrc/control/imu/imu_calibrate_command.hpp"
#include "aruwsrc/control/joint/homing/homing_command.hpp"
#include "aruwsrc/control/joint/homing/trigger/limit_switch_trigger.hpp"
#include "aruwsrc/control/joint/homing/trigger_homed_dual_joint_subsystem.hpp"
#include "aruwsrc/control/joint/joint_subsystem.hpp"
#include "aruwsrc/control/safe_disconnect.hpp"
#include "aruwsrc/control/turret/algorithms/chassis_frame_turret_controller.hpp"
#include "aruwsrc/control/turret/algorithms/turret_dynamic_com_gravity_compensator.hpp"
#include "aruwsrc/control/turret/algorithms/world_frame_chassis_imu_turret_controller.hpp"
#include "aruwsrc/control/turret/algorithms/world_frame_turret_imu_turret_controller.hpp"
#include "aruwsrc/control/turret/constants/turret_constants.hpp"
#include "aruwsrc/control/turret/turret_motor.hpp"
#include "aruwsrc/control/turret/user/turret_quick_turn_command.hpp"
#include "aruwsrc/control/turret/user/turret_user_world_relative_command.hpp"
#include "aruwsrc/drivers_singleton.hpp"
#include "aruwsrc/robot/engineer/algorithms/engineer_transform_subsystem.hpp"
#include "aruwsrc/robot/engineer/algorithms/engineer_transforms.hpp"
#include "aruwsrc/robot/engineer/algorithms/inverse_kinematics/manual_ik_command.hpp"
#include "aruwsrc/robot/engineer/algorithms/inverse_kinematics/trajectory_ik_command.hpp"
#include "aruwsrc/robot/engineer/cube_storage/cube_position_digital_out_command.hpp"
#include "aruwsrc/robot/engineer/cube_storage/cube_storage_subsystem.hpp"
#include "aruwsrc/robot/engineer/cube_storage/engineer_cube_storage_constants.hpp"
#include "aruwsrc/robot/engineer/cube_storage/select_cube_position_command.hpp"
#include "aruwsrc/robot/engineer/engineer_drivers.hpp"
#include "aruwsrc/robot/engineer/engineer_extension_constants.hpp"
#include "aruwsrc/robot/engineer/engineer_setpoint_constants.hpp"
#include "aruwsrc/robot/engineer/engineer_turret_constants.hpp"
#include "aruwsrc/robot/engineer/engineer_turret_subsystem.hpp"
#include "aruwsrc/robot/engineer/engineer_wrist_constants.hpp"
#include "aruwsrc/robot/engineer/score_position_command.hpp"
#include "aruwsrc/robot/engineer/setpoint_move_manual_command.hpp"
#include "aruwsrc/robot/engineer/setpoint_move_position_command.hpp"
#include "aruwsrc/robot/engineer/wrist/wrist_controller_command.hpp"
#include "aruwsrc/robot/engineer/wrist/wrist_move_position_command.hpp"
#include "aruwsrc/robot/engineer/wrist/wrist_setpoints_command.hpp"
#include "aruwsrc/robot/engineer/wrist/wrist_subsystem.hpp"
#include "aruwsrc/util_macros.hpp"

using namespace aruwsrc::algorithms::odometry;
using namespace aruwsrc::control::turret::algorithms;
using namespace aruwsrc::control::buzzer;
using namespace aruwsrc::control::chassis;
using namespace aruwsrc::control::client_display;
using namespace aruwsrc::control::client_display::indicators;
using namespace aruwsrc::control::digital;
using namespace aruwsrc::control::joint;
using namespace aruwsrc::control::joint::homing;
using namespace aruwsrc::control::joint::homing::trigger;
using namespace aruwsrc::control::turret;
using namespace aruwsrc::engineer;
using namespace aruwsrc::engineer::algorithms;
using namespace aruwsrc::engineer::cube_storage;
using namespace aruwsrc::engineer::wrist;
using namespace tap::control;
using namespace tap::gpio;

using tap::algorithms::transforms::Axis;
using tap::algorithms::transforms::Position;
using tap::algorithms::transforms::Transform;
using tap::algorithms::transforms::Vector;
using tap::communication::serial::Remote;
using tap::control::CommandMapper;

/*
 * NOTE: We are using the DoNotUse_getDrivers() function here
 *      because this file defines all subsystems and command
 *      and thus we must pass in the single statically allocated
 *      Drivers class to all of these objects.
 */
driversFunc drivers = DoNotUse_getDrivers;

namespace aruwsrc
{
namespace control
{
aruwsrc::communication::mcb_lite::VirtualCanEncoder turretPitchEncoder(
    drivers(),
    tap::encoder::CanEncoderId::ID2,
    &drivers()->mcbLite,
    tap::can::CanBus::CAN_BUS2,
    false,
    1.0f,
    PITCH_TURRET_ENCODER_HOME);

tap::motor::DjiMotor pitchTurretMotor(
    drivers(),
    PITCH_MOTOR_ID,
    tap::can::CanBus::CAN_BUS1,
    false,
    "Pitch Turret",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M3508* PITCH_TURRET_GEAR_RATIO,
    0,
    &turretPitchEncoder);

tap::motor::DjiMotor yawTurretMotor(
    drivers(),
    YAW_MOTOR_ID,
    CAN_BUS_MOTORS,
    false,
    "Yaw Turret",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M3508* YAW_TURRET_GEAR_RATIO,
    YAW_MOTOR_CONFIG.startEncoderValue);

tap::motor::DjiMotor extensionMotor(
    drivers(),
    aruwsrc::engineer::EXTENSION_MOTOR_ID,
    aruwsrc::engineer::CAN_BUS_EXTENSION,
    true,
    "Extension Motor",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M3508);

aruwsrc::communication::sensors::beam_break::DigitalBeamBreak extensionLimit(
    &drivers()->digital,
    aruwsrc::engineer::EXTENSION_LIMIT_SWITCH_PIN,
    true);

LimitSwitchTrigger extensionTrigger(&extensionLimit);

TriggerHomedJointSubsystem extensionSubsystem(
    drivers(),
    extensionMotor,
    extensionTrigger,
    EXTENSION_CONFIG);

float getLivePitchMinLimit();
float getLivePitchMaxLimit();

aruwsrc::control::turret::TurretMotor pitchEngTurretMotor(
    &pitchTurretMotor,
    PITCH_MOTOR_CONFIG,
    getLivePitchMinLimit,
    getLivePitchMaxLimit);

aruwsrc::control::turret::TurretMotor yawEngTurretMotor(&yawTurretMotor, YAW_MOTOR_CONFIG);

EngineerTurretSubsystem engTurret(
    drivers(),
    pitchEngTurretMotor,
    yawEngTurretMotor,
    &drivers()->mcbLite.imu);

float getLivePitchMinLimit() { return getPitchMinLimit(extensionSubsystem.getPosition()); }

float getLivePitchMaxLimit() { return getPitchMaxLimit(extensionSubsystem.getPosition()); }

aruwsrc::algorithms::odometry::OttoChassisWorldYawObserver yawObserver(engTurret);

aruwsrc::communication::sensors::voltage::FakeVoltageSensor voltageSensor;

tap::motor::DjiMotor leftFrontChassisMotor(
    drivers(),
    aruwsrc::control::chassis::LEFT_FRONT_MOTOR_ID,
    aruwsrc::control::chassis::CAN_BUS_MOTORS,
    false,
    "Left Front Chassis Motor",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M3508);

tap::motor::DjiMotor leftBackChassisMotor(
    drivers(),
    aruwsrc::control::chassis::LEFT_BACK_MOTOR_ID,
    aruwsrc::control::chassis::CAN_BUS_MOTORS,
    false,
    "Left Back Chassis Motor",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M3508);

tap::motor::DjiMotor rightFrontChassisMotor(
    drivers(),
    aruwsrc::control::chassis::RIGHT_FRONT_MOTOR_ID,
    aruwsrc::control::chassis::CAN_BUS_MOTORS,
    false,
    "Right Front Chassis Motor",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M3508);

tap::motor::DjiMotor rightBackChassisMotor(
    drivers(),
    aruwsrc::control::chassis::RIGHT_BACK_MOTOR_ID,
    aruwsrc::control::chassis::CAN_BUS_MOTORS,
    false,
    "Right Back Chassis Motor",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M3508);

tap::encoder::CanEncoder parallelOmniOne(
    drivers(),
    tap::encoder::CanEncoderId::ID0,
    tap::can::CanBus::CAN_BUS2,
    false);

tap::encoder::CanEncoder parallelOmniTwo(
    drivers(),
    tap::encoder::CanEncoderId::ID1,
    tap::can::CanBus::CAN_BUS2,
    true);

tap::encoder::CanEncoder perpendicularOmni(
    drivers(),
    tap::encoder::CanEncoderId::ID2,
    tap::can::CanBus::CAN_BUS2,
    false);
tap::encoder::CanEncoder pulleyEncoder(
    drivers(),
    tap::encoder::CanEncoderId::ID6,
    tap::can::CanBus::CAN_BUS2,
    true);
aruwsrc::communication::sensors::encoder::LampreyEncoder lampreyEncoder(
    drivers(),
    tap::encoder::CanEncoderId::ID7,
    tap::can::CanBus::CAN_BUS2,
    aruwsrc::control::turret::chassis_rel::LAMPREY_CALIBRATION_MAP,
    false);

tap::communication::sensors::current::AnalogCurrentSensor currentSensor(
    {&drivers()->analog,
     aruwsrc::control::chassis::CURRENT_SENSOR_PIN,
     aruwsrc::communication::sensors::current::ACS712_CURRENT_SENSOR_MV_PER_MA,
     aruwsrc::communication::sensors::current::ACS712_CURRENT_SENSOR_ZERO_MA,
     aruwsrc::communication::sensors::current::ACS712_CURRENT_SENSOR_LOW_PASS_ALPHA});

aruwsrc::communication::mcb_lite::VirtualDigitalLimitSwitch cubeStorageLimitSwitch(
    drivers()->mcbLite.digital,
    tap::gpio::Digital::InputPin::B,
    true);

LimitSwitchTrigger cubeStorageTrigger(&cubeStorageLimitSwitch);

aruwsrc::communication::mcb_lite::VirtualDigitalLimitSwitch extensionLimitSwitch(
    drivers()->mcbLite.digital,
    tap::gpio::Digital::InputPin::C,
    true);

aruwsrc::communication::mcb_lite::motor::VirtualDjiMotor cubeStorageMotor(
    drivers(),
    CUBE_STORAGE_MOTOR_ID,
    CUBE_STORAGE_MOTOR_CAN_BUS,
    &drivers()->mcbLite,
    true,
    "Cube Storage Motor",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M3508);

// furthest wrist motor from end effector
tap::motor::DjiMotor wristMotorOne(
    drivers(),
    aruwsrc::engineer::WRIST_MOTOR_1_ID,
    aruwsrc::engineer::CAN_BUS_WRIST,
    false,
    "Wrist Motor 1",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M2006* WRIST_MOTOR_1_GEAR_RATIO);

// middle wrist motor
tap::motor::DjiMotor wristMotorTwo(
    drivers(),
    aruwsrc::engineer::WRIST_MOTOR_2_ID,
    aruwsrc::engineer::CAN_BUS_WRIST,
    true,
    "Wrist Motor 2",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M2006* WRIST_MOTOR_2_GEAR_RATIO);

// closest wrist motor to end effector
tap::motor::DjiMotor wristMotorThree(
    drivers(),
    aruwsrc::engineer::WRIST_THETA3_MOTOR_ID,
    aruwsrc::engineer::CAN_BUS_WRIST,
    false,
    "Wrist Theta3 Motor",
    false,
    tap::motor::DjiMotorEncoder::GEAR_RATIO_M2006* WRIST_MOTOR_3_GEAR_RATIO);

aruwsrc::communication::mcb_lite::VirtualCanEncoder wristEncoderTheta1(
    drivers(),
    aruwsrc::engineer::WRIST_THETA1_ENCODER_ID,
    &drivers()->mcbLite,
    aruwsrc::engineer::CAN_BUS_WRIST,
    false,
    1,
    WRIST_HOME_THETA1);

tap::encoder::CanEncoder wristEncoderTheta2(
    drivers(),
    aruwsrc::engineer::WRIST_THETA2_ENCODER_ID,
    aruwsrc::engineer::CAN_BUS_WRIST,
    false,
    1,
    WRIST_HOME_THETA2);

aruwsrc::communication::can::AruwAnalogSensor mainSuctionAnalogSensor(
    drivers(),
    tap::can::CanBus::CAN_BUS2,
    0x1D6);

aruwsrc::communication::can::AruwPressureSensor mainSuctionPressureSensor(
    &mainSuctionAnalogSensor,
    aruwsrc::communication::can::AruwPressureSensor::Channel::AI1,
    aruwsrc::communication::can::AruwPressureSensor::Calibration{
        .rawMin = 500,
        .rawMax = 565,
        .pressureMin = -100,
        .pressureMax = 0});

// aruwsrc::communication::mcb_lite::VirtualAnalogSensor cubeStoreAnalogSensor(
//     drivers(),
//     tap::can::CanBus::CAN_BUS2,
//     0x1D6);

// aruwsrc::communication::can::AruwPressureSensor leftSuctionPressureSensor(
//     &cubeStoreAnalogSensor,
//     aruwsrc::communication::can::AruwPressureSensor::Channel::AI0,
//     aruwsrc::communication::can::AruwPressureSensor::Calibration{
//         .rawMin = 500,
//         .rawMax = 565,
//         .pressureMin = -100,
//         .pressureMax = 0});

// aruwsrc::communication::can::AruwPressureSensor rightSuctionPressureSensor(
//     &cubeStoreAnalogSensor,
//     aruwsrc::communication::can::AruwPressureSensor::Channel::AI1,
//     aruwsrc::communication::can::AruwPressureSensor::Calibration{
//         .rawMin = 500,
//         .rawMax = 565,
//         .pressureMin = -100,
//         .pressureMax = 0});

/* define subsystems --------------------------------------------------------*/

aruwsrc::control::chassis::XDriveChassisSubsystem chassisSubsystem(
    drivers(),
    &currentSensor,
    &voltageSensor,
    leftFrontChassisMotor,
    leftBackChassisMotor,
    rightFrontChassisMotor,
    rightBackChassisMotor,
    aruwsrc::control::chassis::WHEEL_VELOCITY_PID_CONFIG,
    WHEEL_RADIUS,
    WHEELBASE_RADIUS);

BuzzerSubsystem engineerBuzzer(drivers());

CubeStorageSubsystem cubeStorage(
    drivers(),
    cubeStorageMotor,
    cubeStorageTrigger,
    CUBE_STORAGE_CONFIG);

WristSubsystem wristSubsystem(
    drivers(),
    wristMotorOne,
    wristMotorTwo,
    wristMotorThree,
    wristEncoderTheta2,
    WRIST_CONFIG);

// update vals
DigitalOutSubsystem mainSuckSubsystem(
    drivers(),
    drivers()->digital,
    tap::gpio::Digital::OutputPin::Z,
    true);

DigitalOutSubsystem cubeStoreSuckSubsystem(
    drivers(),
    drivers()->digital,
    tap::gpio::Digital::OutputPin::Y,
    true);

aruwsrc::algorithms::odometry::ThreeDeadwheelOdometryObserver deadwheels(
    &parallelOmniOne,
    &parallelOmniTwo,
    &perpendicularOmni,
    DEADWHEEL_RADIUS);

aruwsrc::algorithms::odometry::ThreeDeadwheelKFOdometry2DSubsystem odometrySubsystem(
    *drivers(),
    deadwheels,
    yawObserver,
    drivers()->chassisIsm,
    INITIAL_CHASSIS_POSITION_X,
    INITIAL_CHASSIS_POSITION_Y,
    INITIAL_CHASSIS_ORIENTATION,
    parallelOneCenterToWheelDistance,
    parallelTwoCenterToWheelDistance,
    perpendicularCenterToWheelDistance,
    odomFrameToRobotFrame);

// transforms
EngineerTransforms transformer(
    odometrySubsystem,
    drivers()->chassisIsm,
    engTurret,
    drivers()->mcbLite.imu,
    extensionSubsystem,
    wristSubsystem,
    cubeStorage);

EngineerTransformSubsystem transformSubsystem(*drivers(), transformer);

ChassisAutoNavController autoNavController(
    *drivers(),
    chassisSubsystem,
    transformer.getWorldToChassis(),
    BEYBLADE_CONFIG,
    nullptr,
    0,
    0);

aruwsrc::control::chassis::ChassisAutorotateCommand chassisAutorotateCommand(
    drivers(),
    &drivers()->controlOperatorInterface,
    &chassisSubsystem,
    &engTurret.yawMotor,
    aruwsrc::control::chassis::ChassisAutorotateCommand::ChassisSymmetry::SYMMETRICAL_180);

inline constexpr float M3508_TORQUE_CONSTANT =
    (tap::motor::DjiMotor::MAX_OUTPUT_C620 / 20.0f) / 0.21f;  // desOut/A / (Nm/A) = desOut/Nm

inline constexpr float M2006_TORQUE_CONSTANT =
    tap::motor::DjiMotor::MAX_OUTPUT_C610 / 1.0f;  // desOut/Nm

TurretDynamicCOMGravityCompensator gravityPitchCompensator(
    {.pointMass = transformer.getCOMBeyondTurretPitch(),
     .worldToTurretPitch = transformer.getWorldToTurretPitch(),
     .motorTorqueConstant = M3508_TORQUE_CONSTANT * PITCH_TURRET_GEAR_RATIO});

ChassisFrameTurretController<Axis::PITCH> chassisFramePitchTurretController(
    engTurret.pitchMotor,
    chassis_rel::PITCH_PID_CONFIG,
    {&gravityPitchCompensator});

ChassisFrameTurretController<tap::algorithms::transforms::Axis::YAW>
    chassisFrameYawTurretController(engTurret.yawMotor, chassis_rel::YAW_PID_CONFIG);

tap::algorithms::SmoothPid worldFramePitchTurretImuPosPid(
    world_rel_turret_imu::PITCH_POS_PID_CONFIG);
tap::algorithms::SmoothPid worldFramePitchTurretImuVelPid(
    world_rel_turret_imu::PITCH_VEL_PID_CONFIG);

WorldFrameTurretImuCascadePidTurretController<tap::algorithms::transforms::Axis::PITCH>
    worldFramePitchTurretImuController(
        transformer.getWorldToTurretPitch(),
        drivers()->mcbLite.imu,
        engTurret.pitchMotor,
        worldFramePitchTurretImuPosPid,
        worldFramePitchTurretImuVelPid);

tap::algorithms::SmoothPid worldFrameYawTurretImuPosPid(world_rel_turret_imu::YAW_POS_PID_CONFIG);
tap::algorithms::SmoothPid worldFrameYawTurretImuVelPid(world_rel_turret_imu::YAW_VEL_PID_CONFIG);

WorldFrameTurretImuCascadePidTurretController<tap::algorithms::transforms::Axis::YAW>
    worldFrameYawTurretImuController(
        transformer.getWorldToTurretPitch(),  // Pitch includes yaw
        drivers()->mcbLite.imu,
        engTurret.yawMotor,
        worldFrameYawTurretImuPosPid,
        worldFrameYawTurretImuVelPid);

BuzzerSubsystem buzzerSubsystem(drivers());

NoteSequenceCommand imuCalibrateSuccessBuzzCommand(
    buzzerSubsystem,
    IMU_CALIBRATE_SUCCESS_NOTES,
    IMU_CALIBRATE_SUCCESS_NOTE_LENGTH_MS);

NoteSequenceCommand imuCalibrateFailBuzzCommand(
    buzzerSubsystem,
    IMU_CALIBRATE_FAIL_NOTES,
    IMU_CALIBRATE_FAIL_NOTE_LENGTH_MS);

/* define client display / HUD related items --------------------------------*/
ClientDisplaySubsystem clientDisplay(drivers());
tap::communication::serial::RefSerialTransmitter refSerialTransmitter(drivers());

/* define commands ----------------------------------------------------------*/
HomingCommand cubeStorageHome(cubeStorage);
HomingCommand extensionHome(extensionSubsystem);

user::TurretUserWorldRelativeCommand turretUserWorldRelativeCommand(
    drivers(),
    drivers()->controlOperatorInterface,
    &engTurret,
    &chassisFrameYawTurretController,
    &chassisFramePitchTurretController,
    &chassisFrameYawTurretController,
    &chassisFramePitchTurretController,
    USER_YAW_INPUT_SCALAR,
    USER_PITCH_INPUT_SCALAR);

SetpointMoveManualCommand cubeManualControl(
    cubeStorage,
    &drivers()->controlOperatorInterface,
    CUBE_STORAGE_MOVE_SPEED,
    SetpointType::CUBE_STORAGE);

SetpointMoveManualCommand extensionManualControl(
    extensionSubsystem,
    &drivers()->controlOperatorInterface,
    EXTENSION_MOVE_SPEED,
    SetpointType::EXTENSION);

aruwsrc::control::chassis::ChassisDriveCommand chassisDriveCommand(
    drivers(),
    &drivers()->controlOperatorInterface,
    &chassisSubsystem);

WristControllerCommand wristControllerCommand(wristSubsystem, &drivers()->controlOperatorInterface);

inline constexpr float WRIST_GRAVITY_TEST_ANGLE = modm::toRadian(30.0f);

uint8_t commandCounter = 0;
bool isSettled = false;

WristControllerCommand wristTheta1NegativeGravityTestCommand(
    wristSubsystem,
    &drivers()->controlOperatorInterface,
    std::pair<uint8_t, float>{0, -WRIST_GRAVITY_TEST_ANGLE},
    &commandCounter,
    &isSettled);
WristControllerCommand wristTheta1ZeroGravityTestCommand(
    wristSubsystem,
    &drivers()->controlOperatorInterface,
    std::pair<uint8_t, float>{0, 0},
    &commandCounter,
    &isSettled);
WristControllerCommand wristTheta1PositiveGravityTestCommand(
    wristSubsystem,
    &drivers()->controlOperatorInterface,
    std::pair<uint8_t, float>{0, WRIST_GRAVITY_TEST_ANGLE},
    &commandCounter,
    &isSettled);

WristControllerCommand wristTheta2NegativeGravityTestCommand(
    wristSubsystem,
    &drivers()->controlOperatorInterface,
    std::pair<uint8_t, float>{1, -WRIST_GRAVITY_TEST_ANGLE},
    &commandCounter,
    &isSettled);
WristControllerCommand wristTheta2ZeroGravityTestCommand(
    wristSubsystem,
    &drivers()->controlOperatorInterface,
    std::pair<uint8_t, float>{1, 0},
    &commandCounter,
    &isSettled);
WristControllerCommand wristTheta2PositiveGravityTestCommand(
    wristSubsystem,
    &drivers()->controlOperatorInterface,
    std::pair<uint8_t, float>{1, WRIST_GRAVITY_TEST_ANGLE},
    &commandCounter,
    &isSettled);

WristControllerCommand wristTheta3NegativeGravityTestCommand(
    wristSubsystem,
    &drivers()->controlOperatorInterface,
    std::pair<uint8_t, float>{2, -WRIST_GRAVITY_TEST_ANGLE},
    &commandCounter,
    &isSettled);
WristControllerCommand wristTheta3ZeroGravityTestCommand(
    wristSubsystem,
    &drivers()->controlOperatorInterface,
    std::pair<uint8_t, float>{2, 0},
    &commandCounter,
    &isSettled);
WristControllerCommand wristTheta3PositiveGravityTestCommand(
    wristSubsystem,
    &drivers()->controlOperatorInterface,
    std::pair<uint8_t, float>{2, WRIST_GRAVITY_TEST_ANGLE},
    &commandCounter,
    &isSettled);

InstantCommand holdExtensionAtCurrentPosition(
    []() {
        commandCounter = 0;
        extensionSubsystem.setSetpoint(extensionSubsystem.getPosition());
    },
    std::array<tap::control::Subsystem*, 1>{&extensionSubsystem});

SetpointMoveManualCommand holdExtensionDuringThetaTest(
    extensionSubsystem,
    &drivers()->controlOperatorInterface,
    0.0f,
    SetpointType::EXTENSION);

SequentialCommand<12> wristGravityCompensationSetpointSequence(
    &wristTheta1NegativeGravityTestCommand,
    &wristTheta1ZeroGravityTestCommand,
    &wristTheta1PositiveGravityTestCommand,
    &wristTheta1ZeroGravityTestCommand,
    &wristTheta2NegativeGravityTestCommand,
    &wristTheta2ZeroGravityTestCommand,
    &wristTheta2PositiveGravityTestCommand,
    &wristTheta2ZeroGravityTestCommand,
    &wristTheta3NegativeGravityTestCommand,
    &wristTheta3ZeroGravityTestCommand,
    &wristTheta3PositiveGravityTestCommand,
    &wristTheta3ZeroGravityTestCommand);

ConcurrentDeadlineCommand<1> wristGravityCompensationTestWithExtensionHold(
    std::array<Command*, 1>{&holdExtensionDuringThetaTest},
    "Wrist gravity compensation test",
    &wristGravityCompensationSetpointSequence);

SequentialCommand<2> wristGravityCompensationTestSequence(
    &holdExtensionAtCurrentPosition,
    &wristGravityCompensationTestWithExtensionHold);

// wrist fold in commands are not fully tuned yet
WristSetpointsCommand wristFoldInCommand(
    wristSubsystem,
    {WRIST_BOTTOM_SETPOINT, WRIST_TOP_SETPOINT, WRIST_IN_SETPOINT});

WristSetpointsCommand wristFoldOutCommand(
    wristSubsystem,
    {WRIST_TOP_SETPOINT, WRIST_BOTTOM_SETPOINT, WRIST_OUT_SETPOINT});

// commands here for sequences, but setpoints never tuned
SetpointMovePositionCommand extensionInCommand(extensionSubsystem, 2);
SetpointMovePositionCommand extensionOutCommand(extensionSubsystem, 2);

// commands for pickup/scoring positions
SetpointMovePositionCommand extensionOut(extensionSubsystem, EXTENSION_SCORE);
SetpointMovePositionCommand extensionIn(extensionSubsystem, EXTENSION_PICKUP);

// rotating cube storage
SetpointMovePositionCommand leftCubePosition(cubeStorage, CUBE_STORAGE_LEFT_SETPOINT);
SetpointMovePositionCommand rightCubePosition(cubeStorage, CUBE_STORAGE_RIGHT_SETPOINT);
SetpointMovePositionCommand centerCubePosition(cubeStorage, CUBE_STORAGE_CENTER_SETPOINT);

ScorePositionCommand scorePositionCommand(extensionSubsystem, wristSubsystem);

SelectCubePositionCommand selectCubeAddPositionCommand(
    cubeStorage,
    true,
    transformer.getCubeStore1ToEndEffector(),
    transformer.getCubeStore2ToEndEffector());
SelectCubePositionCommand selectCubeRemovePositionCommand(
    cubeStorage,
    false,
    transformer.getCubeStore1ToEndEffector(),
    transformer.getCubeStore2ToEndEffector());
CubePositionDigitalOutCommand cubeStorageSuckOnCommand(
    cubeStorage,
    mainSuckSubsystem,
    cubeStoreSuckSubsystem,
    true);
CubePositionDigitalOutCommand cubeStorageSuckOffCommand(
    cubeStorage,
    mainSuckSubsystem,
    cubeStoreSuckSubsystem,
    false);

DigitalOutCommand endEffectorSuckOnCommand(mainSuckSubsystem, true);

DigitalOutCommand endEffectorSuckOffCommand(mainSuckSubsystem, false);

Transform IDENTITY_TRANSFORM;

inverse_kinematics::ManualIKCommand manualIKCommand(
    drivers()->controlOperatorInterface,
    transformer.getChassisToWorld(),
    IDENTITY_TRANSFORM,
    transformer.getWorldToEndEffector(),
    engTurret,
    extensionSubsystem,
    wristSubsystem,
    chassisFrameYawTurretController,
    chassisFramePitchTurretController);

SequentialCommand<3> storeCubeCommand(
    &selectCubeAddPositionCommand,
    &cubeStorageSuckOnCommand,
    // hand down
    // hand release cube
    // hand up
    &centerCubePosition);

SequentialCommand<3> removeCubeCommand(
    &selectCubeRemovePositionCommand,
    // hand suction on
    // hand down
    &cubeStorageSuckOffCommand,
    // hand up
    &centerCubePosition);

autotune::LampreyAutotuneCommand<36, Axis::YAW> lampreyAutotuneCommand(
    drivers(),
    {&engTurret,
     &yawEngTurretMotor,
     &chassisFrameYawTurretController,
     yawTurretMotor.isMotorInverted(),
     1,
     1},
    lampreyEncoder,
    &chassisSubsystem);

PumpIndicator pumpIndicator(refSerialTransmitter, mainSuckSubsystem);
std::vector<HudIndicator*> hudIndicators = {&pumpIndicator};

aruwsrc::control::client_display::ClientDisplayCommand clientDisplayCommand(
    *drivers(),
    clientDisplay,
    hudIndicators);

// Safe disconnect function
RemoteSafeDisconnectFunction remoteSafeDisconnectFunction(drivers());

tap::control::Subsystem dummySubsystem(drivers());

// Original 32 supplied D435_left_infrared optical-frame XYZ positions in meters.
// No waypoint resampling; preserve the measured positions exactly.
// Positions, normals, binormals, and tangents all use right/down/forward (RDF) axes.
// The trajectory was generated with turret yaw at zero, independent of the current turret yaw.
// Convert RDF to the calibrated camera mount's forward/left/up axes; no extra Y inversion.
// Supplied normal = tool +X, binormal = tool +Y, tangent = tool +Z (rod through the ring).
// Transform the complete frame without extra Euler sign flips; IK computes wrist joint angles.
inline constexpr float PATTERN_ENTRY_TIME = 3.0f;
// Duration of the XYZ path after the entry move; waypoint spacing is derived from its size.
inline constexpr float PATTERN_TOTAL_TIME = 8.0f;
inline constexpr float PATTERN_Z_OFFSET =
    0.0f;  // Chassis-frame meters, applied after camera conversion.
    inline constexpr float PATTERN_X_OFFSET = 0.0f;  // Chassis-frame meters, applied after camera conversion.
static_assert(PATTERN_ENTRY_TIME > 0 && PATTERN_TOTAL_TIME > 0);

const std::array cameraPatternPositions{
    Position(-0.0302f, 0.0061f, 0.3474f), Position(-0.0202f, 0.0054f, 0.3474f),
    Position(-0.0106f, 0.0029f, 0.3478f), Position(-0.0013f, -0.0003f, 0.3464f),
    Position(0.0075f, -0.0029f, 0.3425f), Position(0.0162f, -0.0028f, 0.3377f),
    Position(0.0241f, 0.0001f, 0.3326f),  Position(0.0313f, 0.0055f, 0.3282f),
    Position(0.0384f, 0.0124f, 0.3276f),  Position(0.0452f, 0.0194f, 0.3292f),
    Position(0.0520f, 0.0252f, 0.3336f),  Position(0.0582f, 0.0294f, 0.3399f),
    Position(0.0646f, 0.0297f, 0.3475f),  Position(0.0703f, 0.0285f, 0.3556f),
    Position(0.0764f, 0.0246f, 0.3623f),  Position(0.0824f, 0.0184f, 0.3674f),
    Position(0.0887f, 0.0110f, 0.3696f),  Position(0.0952f, 0.0035f, 0.3692f),
    Position(0.1020f, -0.0028f, 0.3657f), Position(0.1092f, -0.0070f, 0.3603f),
    Position(0.1167f, -0.0083f, 0.3540f), Position(0.1251f, -0.0069f, 0.3489f),
    Position(0.1341f, -0.0036f, 0.3461f), Position(0.1432f, 0.0001f, 0.3443f),
    Position(0.1527f, 0.0021f, 0.3452f),  Position(0.1622f, 0.0027f, 0.3483f),
    Position(0.1719f, 0.0047f, 0.3491f),  Position(0.1816f, 0.0062f, 0.3508f),
    Position(0.1913f, 0.0077f, 0.3524f),  Position(0.2011f, 0.0092f, 0.3541f),
    Position(0.2108f, 0.0107f, 0.3558f),  Position(0.2131f, 0.0110f, 0.3562f)};

// Supplied optical RDF normal = tool +X.
const std::array cameraPatternNormals{
    Vector(-0.0299f, 0.0044f, 0.9995f),  Vector(-0.0139f, 0.0025f, 0.9999f),
    Vector(0.0688f, -0.0196f, 0.9974f),  Vector(0.2607f, -0.0756f, 0.9625f),
    Vector(0.4217f, -0.0645f, 0.9044f),  Vector(0.4957f, 0.1052f, 0.8621f),
    Vector(0.4425f, 0.2076f, 0.8724f),   Vector(0.1831f, 0.1579f, 0.9703f),
    Vector(-0.0379f, -0.0371f, 0.9986f), Vector(-0.2050f, -0.1947f, 0.9592f),
    Vector(-0.4669f, -0.3245f, 0.8226f), Vector(-0.6824f, -0.2085f, 0.7006f),
    Vector(-0.7665f, 0.0468f, 0.6406f),  Vector(-0.6439f, 0.3336f, 0.6885f),
    Vector(-0.4720f, 0.3831f, 0.7940f),  Vector(-0.2510f, 0.2694f, 0.9298f),
    Vector(-0.0687f, 0.0753f, 0.9948f),  Vector(0.1269f, -0.1277f, 0.9837f),
    Vector(0.3496f, -0.2644f, 0.8988f),  Vector(0.5435f, -0.2129f, 0.8120f),
    Vector(0.5703f, 0.0072f, 0.8214f),   Vector(0.3753f, 0.1011f, 0.9214f),
    Vector(0.2286f, 0.0830f, 0.9700f),   Vector(0.0408f, 0.0122f, 0.9991f),
    Vector(-0.1880f, -0.0269f, 0.9818f), Vector(-0.3075f, -0.0162f, 0.9514f),
    Vector(-0.1657f, -0.0256f, 0.9858f), Vector(-0.1657f, -0.0256f, 0.9858f),
    Vector(-0.1657f, -0.0256f, 0.9858f), Vector(-0.1657f, -0.0256f, 0.9858f),
    Vector(-0.1657f, -0.0256f, 0.9858f), Vector(-0.1657f, -0.0256f, 0.9858f)};

// Supplied optical RDF binormal = tool +Y.
const std::array cameraPatternBinormals{
    Vector(-0.1442f, -0.9896f, 0.0000f), Vector(-0.1739f, -0.9848f, -0.0000f),
    Vector(-0.2744f, -0.9616f, 0.0000f), Vector(-0.2785f, -0.9605f, 0.0000f),
    Vector(-0.1511f, -0.9885f, 0.0000f), Vector(0.2076f, -0.9782f, 0.0000f),
    Vector(0.4248f, -0.9053f, 0.0000f),  Vector(0.6531f, -0.7573f, 0.0000f),
    Vector(0.6995f, -0.7146f, 0.0000f),  Vector(0.6887f, -0.7251f, 0.0000f),
    Vector(0.5707f, -0.8211f, 0.0000f),  Vector(0.2922f, -0.9564f, 0.0000f),
    Vector(-0.0609f, -0.9981f, 0.0000f), Vector(-0.4599f, -0.8879f, 0.0000f),
    Vector(-0.6301f, -0.7765f, 0.0000f), Vector(-0.7316f, -0.6818f, -0.0000f),
    Vector(-0.7386f, -0.6741f, 0.0000f), Vector(-0.7093f, -0.7049f, 0.0000f),
    Vector(-0.6031f, -0.7976f, 0.0000f), Vector(-0.3648f, -0.9311f, -0.0000f),
    Vector(0.0125f, -0.9999f, 0.0000f),  Vector(0.2600f, -0.9656f, -0.0000f),
    Vector(0.3411f, -0.9400f, 0.0000f),  Vector(0.2869f, -0.9580f, -0.0000f),
    Vector(0.1419f, -0.9899f, 0.0000f),  Vector(0.0528f, -0.9986f, -0.0000f),
    Vector(0.1524f, -0.9883f, 0.0000f),  Vector(0.1524f, -0.9883f, 0.0000f),
    Vector(0.1524f, -0.9883f, 0.0000f),  Vector(0.1524f, -0.9883f, 0.0000f),
    Vector(0.1524f, -0.9883f, 0.0000f),  Vector(0.1524f, -0.9883f, 0.0000f)};

// Original measured RDF tangent directions exactly as supplied, with no component sign flips.
// The RDF-to-chassis rotation applies to every tool-axis direction, without translation.
const std::array cameraPatternTangents{
    Vector(0.9891f, -0.1441f, 0.0302f),
    Vector(0.9847f, -0.1739f, 0.0141f),
    Vector(0.9591f, -0.2737f, -0.0715f),
    Vector(0.9244f, -0.2680f, -0.2714f),
    Vector(0.8941f, -0.1367f, -0.4266f),
    Vector(0.8433f, 0.1790f, -0.5068f),
    Vector(0.7898f, 0.3706f, -0.4888f),
    Vector(0.7348f, 0.6337f, -0.2418f),
    Vector(0.7136f, 0.6985f, 0.0530f),
    Vector(0.6955f, 0.6606f, 0.2827f),
    Vector(0.6755f, 0.4695f, 0.5686f),
    Vector(0.6700f, 0.2047f, 0.7135f),
    Vector(0.6394f, -0.0390f, 0.7679f),
    Vector(0.6114f, -0.3167f, 0.7252f),
    Vector(0.6165f, -0.5003f, 0.6079f),
    Vector(0.6339f, -0.6802f, 0.3682f),
    Vector(0.6706f, -0.7348f, 0.1019f),
    Vector(0.6934f, -0.6977f, -0.1800f),
    Vector(0.7169f, -0.5421f, -0.4383f),
    Vector(0.7560f, -0.2962f, -0.5837f),
    Vector(0.8213f, 0.0103f, -0.5703f),
    Vector(0.8897f, 0.2396f, -0.3887f),
    Vector(0.9118f, 0.3309f, -0.2432f),
    Vector(0.9571f, 0.2866f, -0.0426f),
    Vector(0.9719f, 0.1393f, 0.1899f),
    Vector(0.9501f, 0.0502f, 0.3079f),
    Vector(0.9743f, 0.1502f, 0.1677f),
    Vector(0.9743f, 0.1502f, 0.1677f),
    Vector(0.9743f, 0.1502f, 0.1677f),
    Vector(0.9743f, 0.1502f, 0.1677f),
    Vector(0.9743f, 0.1502f, 0.1677f),
    Vector(0.9743f, 0.1502f, 0.1677f)};
static_assert(cameraPatternTangents.size() == cameraPatternPositions.size());
static_assert(cameraPatternNormals.size() == cameraPatternPositions.size());
static_assert(cameraPatternBinormals.size() == cameraPatternPositions.size());

// Chassis-frame copy populated from camera input on every activation.
using PatternTrajectory = inverse_kinematics::Trajectory6D<cameraPatternPositions.size()>;
PatternTrajectory patternTrajectory;

inverse_kinematics::Trajectory6D<2> patternEntryTrajectory{
    {{{.pose = Transform(), .time = 0.0f},  // Captured on every activation.
      {.pose = Transform(), .time = PATTERN_ENTRY_TIME}}}};

InstantCommand capturePatternTrajectory(
    []() {
        // Use the camera pose at zero turret yaw, not the currently measured turret yaw.
        // Retain the camera's fixed mounting translation and rotation relative to the yaw joint.
        // Fill global storage in place: returning the full trajectory would exceed the MCU stack.
        patternTrajectory.setFromPositionsAndToolFrames(
            cameraPatternPositions,
            cameraPatternNormals,
            cameraPatternBinormals,
            cameraPatternTangents,
            PATTERN_TOTAL_TIME,
            EngineerTransforms::getHypotheticalChassisToTurretYaw(0.0f)
                .composeStatic(TURRET_YAW_TO_REALSENSE)
                .composeStatic(REALSENSE_MOUNT_TO_OPTICAL));
        for (auto& waypoint : patternTrajectory.waypoints)
        {
            const Position position = waypoint.pose.getTranslation();
            waypoint.pose.updateTranslation(
                (position.x() + PATTERN_X_OFFSET) * 2,
                (position.y()) * 2,
                (position.z() + PATTERN_Z_OFFSET) * 2);
        }
        // Match the supplied normal/binormal/tangent frame at the first pattern pose.
        patternEntryTrajectory.waypoints.back().pose = patternTrajectory.atTime(0.0f);
        // Seed from the same joint encoders used by the chassis-frame controllers. Converting
        // the IMU-oriented world pose back to chassis frame can introduce a yaw step at t=0.
        patternEntryTrajectory.waypoints.front().pose = transformer.getChassisToEndEffector();
    },
    std::array<tap::control::Subsystem*, 0>{});

inverse_kinematics::TrajectoryIKCommand<2> patternEntryIKCommand(
    IDENTITY_TRANSFORM,
    IDENTITY_TRANSFORM,
    engTurret,
    extensionSubsystem,
    wristSubsystem,
    chassisFrameYawTurretController,
    chassisFramePitchTurretController,
    patternEntryTrajectory);

inverse_kinematics::TrajectoryIKCommand<cameraPatternPositions.size()> patternIKCommand(
    IDENTITY_TRANSFORM,
    IDENTITY_TRANSFORM,
    engTurret,
    extensionSubsystem,
    wristSubsystem,
    chassisFrameYawTurretController,
    chassisFramePitchTurretController,
    patternTrajectory,
    true,    // Hold the final pose so whileTrue cannot restart the trajectory.
    false);  // Preserve the complete supplied tool frame without extra Euler sign inversions.

// Enter from the measured pose, run the supplied pattern once, then hold until leaving UP.
SequentialCommand<3> patternTraceCommand(
    &capturePatternTrajectory,
    &patternEntryIKCommand,
    &patternIKCommand);

Trigger rightUp =
    TriggerHelpers::switchState(drivers(), Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::UP)
        .whileTrue(&patternTraceCommand);

// joint control mode
Trigger rightMid =
    TriggerHelpers::switchState(drivers(), Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::MID)
        .whileTrue(&turretUserWorldRelativeCommand)
        .whileTrue(&extensionManualControl)
        .whileTrue(&wristControllerCommand)
        .whileTrue(&chassisDriveCommand);

// IK mode
Trigger rightDown =
    TriggerHelpers::switchState(drivers(), Remote::Switch::RIGHT_SWITCH, Remote::SwitchState::DOWN)
        .whileTrue(&manualIKCommand)
        .whileTrue(&chassisDriveCommand);

Trigger wheelDown =
    TriggerHelpers::channelGreaterThan(drivers(), Remote::Channel::WHEEL, 0.5f, false)
        .onTrue(&endEffectorSuckOnCommand);

Trigger wheelUp =
    (!TriggerHelpers::channelGreaterThan(drivers(), Remote::Channel::WHEEL, -0.5f, false))
        .onTrue(&endEffectorSuckOffCommand);

/* initialize subsystems ----------------------------------------------------*/
void initializeSubsystems()
{
    pulleyEncoder.initialize();
    lampreyEncoder.initialize();
    clientDisplay.initialize();
    chassisSubsystem.initialize();
    engTurret.initialize();
    extensionSubsystem.initialize();
    wristSubsystem.initialize();
    cubeStorage.initialize();
    mainSuckSubsystem.initialize();
    cubeStoreSuckSubsystem.initialize();
    transformSubsystem.initialize();
    odometrySubsystem.initialize();
    parallelOmniOne.initialize();
    parallelOmniTwo.initialize();
    perpendicularOmni.initialize();

    wristSubsystem.attachGravityCompConfig({
        .pointMass = transformer.getCOMBeyondWrist(),
        .worldToMountingFrame = transformer.getWorldToExtension(),
        .motor1TorqueConstant = M2006_TORQUE_CONSTANT * WRIST_MOTOR_1_GEAR_RATIO,
        .motor2TorqueConstant = M2006_TORQUE_CONSTANT * WRIST_MOTOR_2_GEAR_RATIO,
        .motor3TorqueConstant = M2006_TORQUE_CONSTANT * WRIST_MOTOR_3_GEAR_RATIO,
    });
    mainSuctionAnalogSensor.initialize();
}

/* register subsystems here -------------------------------------------------*/
void registerEngineerSubsystems(aruwsrc::engineer::Drivers* drivers)
{
    drivers->commandScheduler.registerSubsystem(&chassisSubsystem);
    drivers->commandScheduler.registerSubsystem(&extensionSubsystem);
    drivers->commandScheduler.registerSubsystem(&wristSubsystem);
    drivers->commandScheduler.registerSubsystem(&cubeStorage);
    drivers->commandScheduler.registerSubsystem(&mainSuckSubsystem);
    drivers->commandScheduler.registerSubsystem(&cubeStoreSuckSubsystem);
    drivers->commandScheduler.registerSubsystem(&engTurret);
    drivers->commandScheduler.registerSubsystem(&transformSubsystem);
    drivers->commandScheduler.registerSubsystem(&odometrySubsystem);
    // drivers->commandScheduler.registerSubsystem(&clientDisplay);

    drivers->commandScheduler.registerSubsystem(&dummySubsystem);
}

/* set any default commands to subsystems here ------------------------------*/
void setDefaultEngineerCommands(aruwsrc::engineer::Drivers*)
{
    engTurret.setDefaultCommand(&turretUserWorldRelativeCommand);
    cubeStorage.setDefaultCommand(&cubeManualControl);

    clientDisplay.setDefaultCommand(&clientDisplayCommand);
}

/* add any starting commands to the scheduler here --------------------------*/
void startEngineerCommands(aruwsrc::engineer::Drivers* drivers)
{
    drivers->commandScheduler.addCommand(&clientDisplayCommand);
}

/* register io mappings here ------------------------------------------------*/
void registerEngineerIoMappings(aruwsrc::engineer::Drivers*) {}
}  // namespace control
}  // namespace aruwsrc

std::vector<aruwsrc::control::autotune::TurretAutotuneInterface*> getAutotuneCommands()
{
    static std::vector<aruwsrc::control::autotune::TurretAutotuneInterface*> commands = {
        &aruwsrc::control::lampreyAutotuneCommand};
    return commands;
}

namespace aruwsrc::engineer
{
void initSubsystemCommands(aruwsrc::engineer::Drivers* drivers)
{
    drivers->commandScheduler.setSafeDisconnectFunction(
        &aruwsrc::control::remoteSafeDisconnectFunction);

    aruwsrc::control::initializeSubsystems();

    aruwsrc::control::registerEngineerSubsystems(drivers);

    aruwsrc::control::setDefaultEngineerCommands(drivers);

    aruwsrc::control::startEngineerCommands(drivers);

    aruwsrc::control::registerEngineerIoMappings(drivers);
}
}  // namespace aruwsrc::engineer
#endif
