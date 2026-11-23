#pragma once
#include "hr_config.hpp"
#include "hr_store.hpp"

namespace hr
{
    class PosCheck
    {
    private:
        // 是否在目标点位内
        static bool IsPosition(uint32_t target_pos, int32_t current_pos, uint16_t tolerance);
    public:
        static void CheckPos(uint16_t servo_id, int32_t position, int64_t timeout_ms);
    };

}
