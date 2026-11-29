/*
 * Copyright (c) 2025 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#include "aruw_voltage_current_sensor.hpp"

namespace aruwsrc::communication::can
{
AruwVoltageCurrentSensor::AruwVoltageCurrentSensor(tap::Drivers* drivers, tap::can::CanBus canBus)
    : tap::can::CanRxListener(drivers, CHASSIS_SENSOR_CAN_ID, canBus)
{
}

void AruwVoltageCurrentSensor::processMessage(const modm::can::Message& message)
{
    this->heartbeat.restart(100);
    this->voltage = static_cast<uint16_t>(message.data[1]) << 8 | message.data[0];
    this->current = static_cast<int16_t>(
        static_cast<uint16_t>(message.data[3]) << 8 | message.data[2]);
}

void AruwVoltageCurrentSensor::initialize()
{
    this->attachSelfToRxHandler();
    this->heartbeat.restart(0);
}
}  // namespace aruwsrc::communication::can
