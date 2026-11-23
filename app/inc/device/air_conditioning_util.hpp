#pragma once
#include "hr_modbus_rtu_air_conditioning.hpp"
#include "hr_air_conditioning.hpp"
#include <unordered_map>
#include <functional>

namespace hr::device
{

    class AirConditioningUtil
    {
    public:
        // 设置制冷点
        static std::pair<bool, int> SetCoolingTemperature(std::shared_ptr<hr::device::AirConditioning> air_conditioning, uint16_t temperature, uint8_t retry_count);
        // 设置制热点
        static std::pair<bool, int> SetHeatingTemperature(std::shared_ptr<hr::device::AirConditioning> air_conditioning, uint16_t temperature, uint8_t retry_count);
    };
}
