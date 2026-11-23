#pragma once
#include "hr_modbus_sm45bl_mb.hpp"
#include <cstdint>

namespace hr::device
{
    class Sm45BlUtil
    {
    public:
        static int RunToAngle(uint8_t id, int16_t angle, uint16_t retry_count, uint64_t timeout_ms, const int &signal);
        static int WaitAngle(uint8_t id,
                             int16_t angle,
                             int32_t tolerance,
                             uint16_t retry_count,
                             uint64_t timeout_ms,
                             const int &signal);
    };
}