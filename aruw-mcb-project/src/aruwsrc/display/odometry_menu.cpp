/*
 * Copyright (c) 2026 Advanced Robotics at the University of Washington <robomstr@uw.edu>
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

#include "odometry_menu.hpp"

#include "tap/drivers.hpp"

#include "aruwsrc/algorithms/odometry/odometry_registry.hpp"

namespace aruwsrc::display
{
namespace
{
bool selectLine(int8_t &index, int8_t target)
{
    const bool selected = index == target;
    if (index < INT8_MAX)
    {
        index++;
    }
    return selected;
}
}  // namespace

OdometryMenu::OdometryMenu(
    modm::ViewStack<tap::display::DummyAllocator<modm::IAbstractView> > *vs,
    tap::Drivers *drivers)
    : AbstractMenu<tap::display::DummyAllocator<modm::IAbstractView> >(vs, ODOMETRY_MENU_ID),
      drivers(drivers),
      verticalScroll(drivers, 1, DISPLAY_MAX_ENTRIES)
{
}

void OdometryMenu::draw()
{
    modm::GraphicDisplay &display = getViewStack()->getDisplay();
    display.clear();
    display.setCursor(0, 2);
    display << getMenuName() << modm::endl;

    if (algorithms::odometry::OdometryRegistry::getSourceCount() == 0)
    {
        display << "No odometry" << modm::endl;
        return;
    }

    for (int8_t i = verticalScroll.getSmallestIndexDisplayed();
         i <= verticalScroll.getLargestIndexDisplayed();
         i++)
    {
        display << (i == verticalScroll.getCursorIndex() ? "> " : "  ");
        emitLines(&display, i);
        display << modm::endl;
    }
}

void OdometryMenu::update()
{
    if (algorithms::odometry::OdometryRegistry::getSourceCount() == 0)
    {
        return;
    }

    const int8_t lineCount = emitLines(nullptr, -1);
    if (lineCount != verticalScroll.getSize())
    {
        verticalScroll.setSize(lineCount);
    }
}

void OdometryMenu::shortButtonPress(modm::MenuButtons::Button button)
{
    if (button == modm::MenuButtons::LEFT)
    {
        this->remove();
    }
    else
    {
        verticalScroll.onShortButtonPress(button);
    }
}

bool OdometryMenu::hasChanged()
{
    return verticalScroll.acknowledgeCursorChanged() || updatePeriodicTimer.execute();
}

int8_t OdometryMenu::emitLines(modm::IOStream *stream, int8_t target) const
{
    int8_t index = 0;
    const std::size_t sourceCount = algorithms::odometry::OdometryRegistry::getSourceCount();

    for (std::size_t i = 0; i < sourceCount; i++)
    {
        const auto *source = algorithms::odometry::OdometryRegistry::getSource(i);
        if (source == nullptr || source->interface == nullptr)
        {
            continue;
        }

        const auto *interface = source->interface;
        const auto &location = interface->getCurrentLocation2D();
        const auto &velocity = interface->getCurrentVelocity2D();

        if (selectLine(index, target) && stream != nullptr)
        {
            stream->printf("[%s]", source->name ? source->name : "Odometry");
        }
        if (selectLine(index, target) && stream != nullptr)
        {
            stream->printf("X: %.2f m", static_cast<double>(location.getX()));
        }
        if (selectLine(index, target) && stream != nullptr)
        {
            stream->printf("Y: %.2f m", static_cast<double>(location.getY()));
        }
        if (selectLine(index, target) && stream != nullptr)
        {
            stream->printf(
                "Yaw: %.2f deg",
                static_cast<double>(modm::toDegree(interface->getYaw())));
        }
        if (selectLine(index, target) && stream != nullptr)
        {
            stream->printf("Vx: %.2f m/s", static_cast<double>(velocity.x));
        }
        if (selectLine(index, target) && stream != nullptr)
        {
            stream->printf("Vy: %.2f m/s", static_cast<double>(velocity.y));
        }
    }
    return index;
}
}  // namespace aruwsrc::display
