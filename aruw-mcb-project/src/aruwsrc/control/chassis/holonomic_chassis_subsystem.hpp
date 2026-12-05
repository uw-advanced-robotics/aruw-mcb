/*
 * Copyright (c) 2020-2023 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#ifndef HOLONOMIC_CHASSIS_SUBSYSTEM_HPP_
#define HOLONOMIC_CHASSIS_SUBSYSTEM_HPP_

#include "tap/algorithms/math_user_utils.hpp"
#include "tap/algorithms/ramp.hpp"
#include "tap/communication/sensors/current/current_sensor_interface.hpp"
#include "tap/control/chassis/chassis_subsystem_interface.hpp"
#include "tap/control/chassis/power_limiter.hpp"
#include "tap/drivers.hpp"
// #include "tap/util_macros.hpp"

#include "aruwsrc/control/chassis/controller/chassis_translation_controller_interface.hpp"
#include "aruwsrc/control/chassis/controller/chassis_yaw_controller_interface.hpp"
// #include "aruwsrc/util_macros.hpp"
#include "constants/chassis_constants.hpp"
#include "modm/math/matrix.hpp"

#include "capacitor_bank_power_limiter.hpp"

#if defined(PLATFORM_HOSTED) && defined(ENV_UNIT_TESTS)
#include "tap/mock/dji_motor_mock.hpp"
#else
#include "tap/motor/dji_motor.hpp"
#endif

namespace aruwsrc::control::chassis
{
/**
 * Abstract subsystem for a holonomic chassis
 *
 * The chassis is in a right handed coordinate system with the x coordinate pointing towards the
 * front of the chassis. As such, when looking down at the robot from above, the positive y
 * coordinate is to the left of the robot, and positive z is up. Also, the chassis rotation is
 * positive when rotating counterclockwise around the z axis.
 */
class HolonomicChassisSubsystem : public tap::control::chassis::ChassisSubsystemInterface
{
public:
    HolonomicChassisSubsystem(
        tap::Drivers* drivers,
        tap::communication::sensors::current::CurrentSensorInterface* currentSensor,
        tap::communication::sensors::voltage::VoltageSensorInterface* voltageSensor,
        communication::can::cap_bank::CapacitorBank* capacitorBank = nullptr);

    /**
     * Used to index into matrices returned by functions of the form get*Velocity*().
     */
    enum ChassisVelIndex
    {
        X = 0,
        Y = 1,
        R = 2,
    };

    static inline float getMaxWheelSpeed(bool refSerialOnline, float chassisPowerLimit)
    {
        if (!refSerialOnline)
        {
            chassisPowerLimit = 0;
        }

        // only re-interpolate when needed (since this function is called a lot and the chassis
        // power limit rarely changes, this helps cut down on unnecessary array
        // searching/interpolation)
        if (lastComputedMaxWheelSpeed.first != (int)chassisPowerLimit)
        {
            lastComputedMaxWheelSpeed.first = (int)chassisPowerLimit;
            lastComputedMaxWheelSpeed.second =
                CHASSIS_POWER_TO_SPEED_INTERPOLATOR.interpolate(chassisPowerLimit);
        }

        return lastComputedMaxWheelSpeed.second;
    }

    static inline float getChassisPowerLimit(tap::Drivers* drivers)
    {
        float refereeLimit = drivers->refSerial.getRobotData().chassis.powerConsumptionLimit;

        if (capacitorBank != nullptr && capacitorBank->isSprinting() && capacitorBank->isOnline() &&
            capacitorBank->getState() == communication::can::cap_bank::State::BOOST)
        {
            // During sprint the motors may draw from BOTH the battery (up to
            // refereeLimit) and the cap bank (up to availableSupplyPower).
            // Total power budget = battery contribution + cap contribution.
            // The ceiling rises only when the bank has ACKNOWLEDGED Boost in
            // STATUS — a bank that is offline, faulted (error flag latches it
            // out of Boost), draining, or still settling won't actually cover
            // the excess, and raising the ceiling anyway would dump the
            // overdraw on the battery and drain the referee buffer. Depleted
            // caps need no special case: the bank stays in Boost below the
            // 10 V floor but reports availableSupplyPower = 0.
            return refereeLimit + static_cast<float>(capacitorBank->getAvailableSupplyPower());
        }

        return refereeLimit;
    }

    void refresh() override final;

    virtual void runMotorControllers() = 0;

    /**
     * Updates the desired wheel RPM based on the passed in x, y, and r components of
     * movement. See the class comment for x and y terminology (should be in right hand coordinate
     * system).
     *
     * @param[in] x The desired velocity of the wheels to move in the x direction.
     *      So if x=1000, the chassis algorithm will attempt to apply 1000 RPM to motors
     *      in order to move the chassis forward.
     * @param[in] y The desired velocity of the wheels to move in the y direction.
     *      See x param for further description.
     * @param[in] r The desired velocity of the wheels to rotate the chassis.
     *      See x param for further description.
     */
    virtual void setDesiredOutput(float x, float y, float r) = 0;

    /**
     * Zeros out the desired motor RPMs for all motors, but importantly doesn't zero out any other
     * chassis state information like desired rotation.
     */
    virtual void setZeroRPM() = 0;

    /**
     * When the desired rotational wheel speed is large, you can slow down your translational speed
     * to make a tighter and more controllable turn. This function that can be used to scale down
     * the translational chassis speed based on the desired rotational wheel speed.
     *
     * @param chassisRotationDesiredWheelspeed The desired rotational component of the chassis, in
     * wheel RPM.
     * @return A value between [0, 1] that is inversely proportional to the square of
     * chassisRotationDesiredWheelspeed. You then multiply your desired translational RPM by this
     * value.
     */
    mockable float calculateRotationTranslationalGain(float chassisRotationDesiredWheelspeed);

    /**
     * @return The actual chassis velocity in chassis relative frame, as a vector <vx, vy, vz>,
     *      where vz is rotational velocity. This is the velocity calculated from the chassis's
     *      encoders. Units: m/s
     */
    virtual modm::Matrix<float, 3, 1> getActualVelocityChassisRelative() const override = 0;

    const char* getName() const override { return "Chassis"; }

    inline void attachTranslationController(
        controller::ChassisTranslationControllerInterface* controller)
    {
        if (translationController == controller) return;
        if (controller) controller->initialize();
        translationController = controller;
    }

    inline void attachYawController(controller::ChassisYawControllerInterface* controller)
    {
        if (yawController == controller) return;
        if (controller) controller->initialize();
        yawController = controller;
    }

protected:
    static modm::Pair<int, float> lastComputedMaxWheelSpeed;
    static communication::can::cap_bank::CapacitorBank* capacitorBank;

    tap::algorithms::Ramp yawVelRamp;

    tap::communication::sensors::current::CurrentSensorInterface* currentSensor;

    CapBankPowerLimiter chassisPowerLimiter;

    controller::ChassisTranslationControllerInterface* translationController;
    controller::ChassisYawControllerInterface* yawController;

    virtual void limitChassisPower() = 0;

    /**
     * Converts the velocity matrix from raw RPM to wheel velocity in rad/s.
     */
    inline modm::Matrix<float, 4, 1> convertRawRPM(const modm::Matrix<float, 4, 1>& mat) const
    {
        static constexpr float ratio = 2.0f * M_PI / 60.0f;
        return mat * ratio;
    }

};  // class HolonomicChassisSubsystem

}  // namespace aruwsrc::control::chassis

#endif  // HOLONOMIC_CHASSIS_SUBSYSTEM_HPP_
