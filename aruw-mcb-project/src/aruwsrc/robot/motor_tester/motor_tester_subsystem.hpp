/*
 * Copyright (c) 2023-2024 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#ifndef MOTOR_SUBSYSTEM_HPP_
#define MOTOR_SUBSYSTEM_HPP_

#include "tap/communication/serial/remote.hpp"
#include "tap/control/subsystem.hpp"
#include "tap/drivers.hpp"
#include "tap/motor/dji_motor.hpp"
#include "tap/algorithms/smooth_pid.hpp"
#include "tap/architecture/clock.hpp"

#include "motor_tester_constants.hpp"

namespace aruwsrc::motor_tester
{
class MotorSubsystem : public tap::control::Subsystem
{
public:
    MotorSubsystem(
        tap::Drivers* drivers,
        tap::motor::MotorInterface& motor,
        tap::algorithms::SmoothPidConfig pidConfig
        )
        : Subsystem(drivers),
          motor(motor),
          //velocityPid(pidConfig)
          //desiredOutput(0)
          positionPid(pidConfig)
    { 
    }

    inline void initialize() override
    {
        this->motor.initialize();
        this->motor.getEncoder()->resetEncoderValue();
        desiredPosition = motor.getEncoder()->getPosition().getUnwrappedValue();
        positionPid.reset();
        prevTime = tap::arch::clock::getTimeMicroseconds();
    };

    // inline void setDesiredOutput(float output) {
    //     if (output > tap::motor::DjiMotor::MAX_OUTPUT_C620)
    //     {
    //         desiredOutput = tap::motor::DjiMotor::MAX_OUTPUT_C620;
    //     }
    //     else if (output < -tap::motor::DjiMotor::MAX_OUTPUT_C620)
    //     {
    //         desiredOutput = -tap::motor::DjiMotor::MAX_OUTPUT_C620;
    //     }
    //     else
    //     {
    //         desiredOutput = output;
    //     }
    // }

    // inline void setDesiredVelocity(float velocity){
    //     desiredVelocity = velocity;
    // }

    inline void setDesiredPosition(float position){
        desiredPosition = position;
    }

    inline void refresh() override
    {
        // const uint32_t curTime = tap::arch::clock::getTimeMilliseconds();
        // const uint32_t dt = curTime - prevTime;
        // prevTime = curTime;

        // const float currentVelocity = motor.getEncoder()->getVelocity() * 60.0f / M_TWOPI;

        // velocityPid.runControllerDerivateError(desiredVelocity - currentVelocity, dt);

        // motor.setDesiredOutput(velocityPid.getOutput());
        const uint32_t curTime = tap::arch::clock::getTimeMicroseconds();
        const float dt = static_cast<float>(curTime - prevTime) / 1'000'000.0f;
        prevTime = curTime;

        const float currentPosition = motor.getEncoder()->getPosition().getUnwrappedValue();
        const float positionError = desiredPosition - currentPosition;
        const float measuredVelocity = motor.getEncoder()->getVelocity();

        motor.setDesiredOutput(positionPid.runController(positionError, measuredVelocity, dt));
    }
   
    // inline float getDesiredOutput()
    // {
    //     return desiredOutput;
    // }

    //  inline float getDesiredVelocity()
    // {
    //     return desiredVelocity;
    // }

    inline void holdCurrentPosition(){
        setDesiredPosition(motor.getEncoder()->getPosition().getUnwrappedValue());
    }

    inline float getDesiredPosition(){
        return desiredPosition;
    }

    inline void refreshSafeDisconnect() override {         
        // setDesiredVelocity(0); 
        motor.setDesiredOutput(0);
    }


    const char* getName() const override { return "Motor"; }

private:
    tap::motor::MotorInterface& motor;
    //tap::algorithms::SmoothPid velocityPid;
    tap::algorithms::SmoothPid positionPid;

    //float desiredVelocity{0};
    float desiredPosition{0};
    uint32_t prevTime{0};
};

}  // namespace aruwsrc::motor_tester

#endif
