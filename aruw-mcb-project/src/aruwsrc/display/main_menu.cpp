/*
 * Copyright (c) 2020-2022 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#include "main_menu.hpp"

#include "tap/drivers.hpp"

using namespace tap::display;

#ifdef SSH1106_OLED
#define ENTRIES 7
#else
#define ENTRIES 18
#endif

namespace aruwsrc
{
namespace display
{
MainMenu::MainMenu(
    modm::ViewStack<tap::display::DummyAllocator<modm::IAbstractView>>* stack,
    tap::Drivers* drivers,
    communication::serial::VisionCoprocessor* visionCoprocessor,
    communication::can::TurretMCBCanComm* turretMCBCanCommBus1,
    communication::can::TurretMCBCanComm* turretMCBCanCommBus2,
    aruwsrc::communication::mcb_lite::MCBLite* mcbLite1,
    aruwsrc::communication::mcb_lite::MCBLite* mcbLite2,
    communication::can::cap_bank::CapacitorBank* capacitorBank,
    aruwsrc::communication::rtt::RttTelemetry* rttTelemetry,
    tap::algorithms::odometry::Odometry2DInterface* odometry
    )
    : modm::StandardMenu<tap::display::DummyAllocator<modm::IAbstractView>>(stack, MAIN_MENU_ID),
      drivers(drivers),
      imuCalibrateMenu(stack, drivers),
      autotuneMenu(stack, drivers, ENTRIES),
      limitSwitchMenu(stack, drivers),
      cvMenu(stack, drivers, visionCoprocessor),
      visionCoprocessorMenu(stack, drivers, visionCoprocessor),
      errorMenu(stack, drivers, ENTRIES),
      hardwareTestMenu(stack, drivers),
      motorMenu(stack, drivers, ENTRIES),
      commandSchedulerMenu(stack, drivers, ENTRIES),
      refSerialMenu(stack, drivers),
      imuMenu(stack, &drivers->mpu6500),
      turretStatusMenuBus1(stack, turretMCBCanCommBus1),
      turretStatusMenuBus2(stack, turretMCBCanCommBus2),
      mcbLiteMenu1(stack, mcbLite1),
      mcbLiteMenu2(stack, mcbLite2),
      aboutMenu(stack),
      sentryStrategyMenu(stack, visionCoprocessor),
      capBankMenu(stack, capacitorBank),
      rttMenu(stack, rttTelemetry),
      odometryMenu(stack, drivers, odometry),
      visionCoprocessor(visionCoprocessor),
      turretMCBCanCommBus1(turretMCBCanCommBus1),
      turretMCBCanCommBus2(turretMCBCanCommBus2),
      mcbLite1(mcbLite1),
      mcbLite2(mcbLite2),
      capacitorBank(capacitorBank),
      rttTelemetry(rttTelemetry),
      odometry(odometry)
{
}

void MainMenu::initialize()
{
    addEntry(
        ImuCalibrateMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addImuCalibrateMenuCallback));
    addEntry(
        AutotuneMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addAutotuneMenuCallback));
    addEntry(
        ErrorMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addErrorMenuCallback));
    if (this->visionCoprocessor != nullptr)
    {
        addEntry(
            CVMenu::getMenuName(),
            modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
                this,
                &MainMenu::addCVMenuCallback));
    }
    addEntry(
        VisionCoprocessorMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addVisionCoprocessorMenuCallback));
    addEntry(
        MotorMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addMotorMenuCallback));
    addEntry(
        OdometryMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addOdometryMenuCallback));
#if defined(TARGET_ENGINEER) || defined(TARGET_DART)
    addEntry(
        LimitSwitchMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addLimitSwitchMenuCallback));
#endif
    addEntry(
        RefSerialMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addRefSerialMenuCallback));
    addEntry(
        imuMenu.getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addImuMenuCallback));
    if (this->turretMCBCanCommBus1 != nullptr)
        addEntry(
            "Turret MCB Menu Bus 1",
            modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
                this,
                &MainMenu::addTurretMCBMenuBus1Callback));
    if (this->turretMCBCanCommBus2 != nullptr)
        addEntry(
            "Turret MCB Menu Bus 2",
            modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
                this,
                &MainMenu::addTurretMCBMenuBus2Callback));
    if (this->mcbLite1 != nullptr)
        addEntry(
            "MCB Lite Menu 1",
            modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
                this,
                &MainMenu::addMCBLiteMenu1Callback));
    if (this->mcbLite2 != nullptr)
        addEntry(
            "MCB Lite Menu 2",
            modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
                this,
                &MainMenu::addMCBLiteMenu2Callback));
    addEntry(
        CommandSchedulerMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addCommandSchedulerCallback));
    addEntry(
        HardwareTestMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addHardwareTestMenuCallback));
    addEntry(
        AboutMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addAboutMenuCallback));
    if (this->capacitorBank != nullptr)
        addEntry(
            CapacitorBankMenu::getMenuName(),
            modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
                this,
                &MainMenu::addCapacitorBankMenuCallback));
    addEntry(
        RttMenu::getMenuName(),
        modm::MenuEntryCallback<DummyAllocator<modm::IAbstractView>>(
            this,
            &MainMenu::addRttMenuCallback));
   
        
    setTitle("Main Menu");
}

void MainMenu::addImuCalibrateMenuCallback()
{
    ImuCalibrateMenu* icm = new (&imuCalibrateMenu) ImuCalibrateMenu(getViewStack(), drivers);
    getViewStack()->push(icm);
}

void MainMenu::addAutotuneMenuCallback()
{
    AutotuneMenu* atm = new (&autotuneMenu) AutotuneMenu(getViewStack(), drivers, ENTRIES);
    getViewStack()->push(atm);
}

void MainMenu::addLimitSwitchMenuCallback()
{
    LimitSwitchMenu* lsm = new (&limitSwitchMenu) LimitSwitchMenu(getViewStack(), drivers);
    getViewStack()->push(lsm);
}

void MainMenu::addCVMenuCallback()
{
    CVMenu* cvm = new (&cvMenu) CVMenu(getViewStack(), drivers, visionCoprocessor);
    getViewStack()->push(cvm);
}

void MainMenu::addVisionCoprocessorMenuCallback()
{
    VisionCoprocessorMenu* vcm = new (&visionCoprocessorMenu)
        VisionCoprocessorMenu(getViewStack(), drivers, visionCoprocessor);
    getViewStack()->push(vcm);
}

void MainMenu::addErrorMenuCallback()
{
    // em actually points to errorMenu
    ErrorMenu* em = new (&errorMenu) ErrorMenu(getViewStack(), drivers, ENTRIES);
    getViewStack()->push(em);
}

void MainMenu::addHardwareTestMenuCallback()
{
    HardwareTestMenu* htm = new (&hardwareTestMenu) HardwareTestMenu(getViewStack(), drivers);
    getViewStack()->push(htm);
}

void MainMenu::addMotorMenuCallback()
{
    MotorMenu* mm = new (&motorMenu) MotorMenu(getViewStack(), drivers, ENTRIES);
    getViewStack()->push(mm);
}

void MainMenu::addCommandSchedulerCallback()
{
    CommandSchedulerMenu* csm =
        new (&commandSchedulerMenu) CommandSchedulerMenu(getViewStack(), drivers, ENTRIES);
    getViewStack()->push(csm);
}

void MainMenu::addRefSerialMenuCallback()
{
    RefSerialMenu* rsm = new (&refSerialMenu) RefSerialMenu(getViewStack(), drivers);
    getViewStack()->push(rsm);
}

void MainMenu::addImuMenuCallback()
{
    tap::communication::sensors::imu::ImuMenu* imc =
        new (&imuMenu) tap::communication::sensors::imu::ImuMenu(getViewStack(), &drivers->mpu6500);
    getViewStack()->push(imc);
}

void MainMenu::addTurretMCBMenuBus1Callback()
{
    TurretMCBMenu* tsm =
        new (&turretStatusMenuBus1) TurretMCBMenu(getViewStack(), turretMCBCanCommBus1);
    getViewStack()->push(tsm);
}

void MainMenu::addTurretMCBMenuBus2Callback()
{
    TurretMCBMenu* tsm =
        new (&turretStatusMenuBus2) TurretMCBMenu(getViewStack(), turretMCBCanCommBus2);
    getViewStack()->push(tsm);
}

void MainMenu::addMCBLiteMenu1Callback()
{
    MCBLiteMenu* mlm = new (&mcbLiteMenu1) MCBLiteMenu(getViewStack(), mcbLite1);
    getViewStack()->push(mlm);
}

void MainMenu::addMCBLiteMenu2Callback()
{
    MCBLiteMenu* mlm = new (&mcbLiteMenu2) MCBLiteMenu(getViewStack(), mcbLite2);
    getViewStack()->push(mlm);
}

void MainMenu::addAboutMenuCallback()
{
    AboutMenu* abtm = new (&aboutMenu) AboutMenu(getViewStack());
    getViewStack()->push(abtm);
}

void MainMenu::addSentryStrategyMenuCallback()
{
    SentryStrategyMenu* ssm =
        new (&sentryStrategyMenu) SentryStrategyMenu(getViewStack(), visionCoprocessor);
    getViewStack()->push(ssm);
}

void MainMenu::addCapacitorBankMenuCallback()
{
    CapacitorBankMenu* cbm = new (&capBankMenu) CapacitorBankMenu(getViewStack(), capacitorBank);
    getViewStack()->push(cbm);
}

void MainMenu::addRttMenuCallback()
{
    RttMenu* rttm = new (&rttMenu) RttMenu(getViewStack(), rttTelemetry);
    getViewStack()->push(rttm);
}

void MainMenu::addOdometryMenuCallback(){
    OdometryMenu* om = new(&odometryMenu) OdometryMenu(getViewStack(), drivers, odometry);
    getViewStack()->push(om);
}
}  // namespace display

}  // namespace aruwsrc
