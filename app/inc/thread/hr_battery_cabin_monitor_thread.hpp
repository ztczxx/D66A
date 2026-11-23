#pragma once

#include <cstdint>
#include "hr_battery.hpp"
namespace hr::thread
{
        // 电池舱监控线程
        int BatteryCabinMonitor(std::shared_ptr<hr::device::BatteryCabin> battery_cabin);
}