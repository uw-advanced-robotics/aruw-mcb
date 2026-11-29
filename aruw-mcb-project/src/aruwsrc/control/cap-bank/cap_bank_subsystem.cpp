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

#include "cap_bank_subsystem.hpp"

namespace aruwsrc::control::cap_bank
{
CapBankSubsystem::CapBankSubsystem(
    tap::Drivers* drivers,
    communication::can::cap_bank::CapacitorBank& capacitorBank,
    const communication::can::AruwVoltageCurrentSensor& chassisSensor)
    : Subsystem(drivers),
      capacitorBank(capacitorBank),
      chassisSensor(chassisSensor),
      capacitorsEnabled(false),
      capBankTestCommand(this)
{
    this->setTestCommand(&this->capBankTestCommand);
    this->capacitorBank.setSprinting(communication::can::cap_bank::SprintMode::NO_SPRINT);
    this->messageTimer.restart(20);
}

void CapBankSubsystem::refresh()
{
    if (!this->messageTimer.execute())
    {
        return;
    }
    messageTimer.restart(20);

    using communication::can::cap_bank::CapCommandMode;

    // MCB sends CAP_COMMAND: mode + referee ref_limit. Cap firmware does control.
    CapCommandMode mode;
    if (!this->capacitorsEnabled)
    {
        this->capacitorBank.setSprinting(communication::can::cap_bank::SprintMode::NO_SPRINT);
        mode = CapCommandMode::OFF;
    }
    else if (!this->chassisSensor.isOnline())
    {
        // No fresh 0x1C5 chassis sensor → cap firmware cannot trust P_battery.
        // Hold voltage with PWM off (no charge, no discharge).
        mode = CapCommandMode::IDLE;
    }
    else if (!this->drivers->refSerial.getRefSerialReceivingData())
    {
        // No referee data → don't know the power budget. Hold caps at current
        // voltage (no charge, no discharge) until the referee system connects.
        mode = CapCommandMode::IDLE;
    }
    else if (this->capacitorBank.isSprinting())
    {
        mode = CapCommandMode::DISCHARGE;
    }
    else
    {
        // Keep sending CHARGE even at 100% SOC: the cap-bank firmware holds with
        // PWM off at 22.0 V and waits until 21.0 V to resume. Sending IDLE at 100%
        // would kick the firmware into Standby, wiping its hysteresis state and
        // causing 21.9 V <-> 22.00 V chatter. This is due to the software design of Cap Bank
        mode = CapCommandMode::CHARGE;
    }

    this->capacitorBank.sendCapCommand(mode);
}
}  // namespace aruwsrc::control::cap_bank
