#pragma once
#include <cstdint>
#include "hr_servo.hpp"
namespace hr::thread
{
    // 伺服监控线程
    int SerialModbusServoMonitor(const std::string &serial_name);
}