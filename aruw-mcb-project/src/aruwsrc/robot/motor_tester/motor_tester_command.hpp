#ifndef MOTOR_TESTER_COMMAND_HPP_
#define MOTOR_TESTER_COMMAND_HPP_

#include "tap/communication/serial/remote.hpp"
#include "tap/control/command.hpp"
#include "tap/drivers.hpp"
#include "tap/motor/dji_motor.hpp"

#include "motor_tester_subsystem.hpp"

namespace aruwsrc::motor_tester
{
/** Reads a remote channel and relays the scaled value to a MotorSubsystem. */
class MotorCommand : public tap::control::Command
{
public:
    /**
     * @param sensitivity Scale applied to the channel value in [-1, 1]; 1 maps full stick to
     * the maximum motor output.
     */
    MotorCommand(
        tap::Drivers* drivers,
        MotorSubsystem* subsystem,
        tap::communication::serial::Remote::Channel channel,
        // float sensitivity,
        //float maxOutput = tap::motor::DjiMotor::MAX_OUTPUT_C620
        // float maxVelocity
        float maxPosition
        )
        : drivers(drivers),
          subsystem(subsystem),
          channel(channel),
          //sensitivity(sensitivity),
          //maxOutput(maxOutput)
        //   maxVelocity(maxVelocity)
          maxPosition(maxPosition)

    {
        addSubsystemRequirement(subsystem);
    }

    const char* getName() const override { return "motor command"; }

    void initialize() override {}

    void execute() override
    {
        // subsystem->setDesiredOutput(drivers->remote.getChannel(channel) * sensitivity * maxOutput);
        // subsystem->setDesiredVelocity(drivers->remote.getChannel(channel) * maxVelocity);
        subsystem->setDesiredPosition(drivers->remote.getChannel(channel) * maxPosition);
    }

    void end(bool) override { 
        // subsystem->setDesiredOutput(0); 
        // subsystem->setDesiredVelocity(0);
        // subsystem->setDesiredPosition(0);
        subsystem->holdCurrentPosition();
    }

    bool isFinished() const override { return false; }

private:
    tap::Drivers* drivers;
    MotorSubsystem* subsystem;
    tap::communication::serial::Remote::Channel channel;
    //float maxOutput;
    //float sensitivity;
    // float maxVelocity;
    float maxPosition;
};

}  // namespace aruwsrc::motor_tester

#endif  // MOTOR_TESTER_COMMAND_HPP_
