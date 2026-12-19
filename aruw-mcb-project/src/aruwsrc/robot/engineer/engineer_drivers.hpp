/*
 * Copyright (c) 2020-2021 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#ifndef ENGINEER_DRIVERS_HPP_
#define ENGINEER_DRIVERS_HPP_

#include "tap/drivers.hpp"

#if defined(PLATFORM_HOSTED) && defined(ENV_UNIT_TESTS)
#include "aruwsrc/mock/control_operator_interface_mock.hpp"
#include "aruwsrc/mock/oled_display_mock.hpp"
#include "aruwsrc/mock/vision_coprocessor_mock.hpp"
#include "aruwsrc/mock/turret_mcb_can_comm_mock.hpp"

#else
#include "aruwsrc/communication/can/turret_mcb_can_comm.hpp"
#include "aruwsrc/communication/mcb-lite/mcb_lite.hpp"
#include "aruwsrc/communication/rtt/rtt_telemetry.hpp"
#include "aruwsrc/communication/sensors/imu/ism330/ism330.hpp"
#include "aruwsrc/communication/serial/vision_coprocessor.hpp"
#include "aruwsrc/control/control_operator_interface.hpp"
#include "aruwsrc/display/oled_display.hpp"
#include "aruwsrc/robot/engineer/waypoint_data_packet_injection.hpp"
#include "aruwsrc/robot/engineer/engineer_control_operator_interface.hpp"

#endif

namespace aruwsrc::engineer
{
class Drivers : public tap::Drivers
{
    friend class DriversSingleton;

#ifdef ENV_UNIT_TESTS
public:
#endif

    Drivers()
        : tap::Drivers(),
          rttTelemetry(this),
          controlOperatorInterface(this),
          visionCoprocessor(this),
          oledDisplay(this, &visionCoprocessor, nullptr, nullptr, &mcbLite, nullptr, nullptr, &rttTelemetry),
          chassisIsm(),
          mcbLite(this, tap::communication::serial::Uart::Uart7)
    {
        visionCoprocessor.setTelemetry(&rttTelemetry);
    }

#if defined(PLATFORM_HOSTED) && defined(ENV_UNIT_TESTS)
    testing::NiceMock<mock::ControlOperatorInterfaceMock> controlOperatorInterface;
    testing::NiceMock<mock::VisionCoprocessorMock> visionCoprocessor;
    testing::NiceMock<mock::OledDisplayMock> oledDisplay;
    serial::EngineerCVCommunication engineerCVCommunication;

    testing::NiceMock<mock::TurretMCBCanCommMock> turretMCBCanCommBus1;
    testing::NiceMock<mock::TurretMCBCanCommMock> turretMCBCanCommBus2;
#else
public:
    communication::rtt::RttTelemetry rttTelemetry;
    engineer::EngineerControlOperatorInterface controlOperatorInterface;
    communication::serial::VisionCoprocessor visionCoprocessor;
    display::OledDisplay oledDisplay;
    aruwsrc::communication::sensors::imu::ism330::ISM330 chassisIsm;
    aruwsrc::communication::mcb_lite::MCBLite mcbLite;

    void init(const float mainLoopFrequency)
    {
        visionCoprocessor.initializeCV();
        oledDisplay.initialize();
        digital.configureInputPullMode(
            tap::gpio::Digital::B,
            tap::gpio::Digital::InputPullMode::PullUp);
        digital.configureInputPullMode(
            tap::gpio::Digital::D,
            tap::gpio::Digital::InputPullMode::PullUp);
        digital.configureInputPullMode(
            tap::gpio::Digital::T,
            tap::gpio::Digital::InputPullMode::PullUp);
        chassisIsm.initialize(mainLoopFrequency, 0.1f, 0.0f);
        chassisIsm.setCalibrationSamples(4000);
        mpu6500.setCalibrationSamples(4000);
        chassisIsm.setMountingTransform(
            tap::algorithms::transforms::Transform(0, 0, 0, M_PI, 0, M_PI_2));
        mcbLite.initialize();
        // mcbLite.imu.sendMountingTransform(...);
        mcbLite.imu.initialize(mainLoopFrequency, 0.2f, 0.0f);
        mcbLite.pwm.setTimerFrequency(tap::gpio::Pwm::Timer::TIMER8, 500);
        mcbLite.pwm.start(tap::gpio::Pwm::Timer::TIMER8);
        mcbLite.digital.configureInputPullMode(
            tap::gpio::Digital::InputPin::B,
            tap::gpio::Digital::InputPullMode::PullUp);  // r threy pullup or pull down
        mcbLite.digital.configureInputPullMode(
            tap::gpio::Digital::InputPin::C,
            tap::gpio::Digital::InputPullMode::PullUp);
    }

    void updateIo()
    {
        visionCoprocessor.updateSerial();
        oledDisplay.updateDisplay();
        chassisIsm.read();
        mcbLite.updateSerial();
    }

    void update()
    {
        if ((counter + offset) % period == 0) {
            EngineerWaypointDataFromCoprocessor::injectWaypointDataPacket(visionCoprocessor);
            offset = rand() % period;
            times_run++;
        }
        counter++;

        visionCoprocessor.sendMessage();
        mcbLite.sendData();
        oledDisplay.updateMenu();
        rttTelemetry.updateTelemetryAsync();
        chassisIsm.periodicIMUUpdate();
    }

private:
    uint32_t counter = 0;
    uint32_t offset = 0;
    uint32_t times_run = 0;
    static constexpr uint32_t period = 10000; // 20 secs

#endif
};  // class aruwsrc::EngineerDrivers
}  // namespace aruwsrc::engineer

#endif  // ENGINEER_DRIVERS_HPP_
