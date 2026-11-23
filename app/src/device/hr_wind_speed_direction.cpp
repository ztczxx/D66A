#include "hr_wind_speed_direction.hpp"

namespace hr::device
{
    // 获得风速和风向
    std::pair<bool, int> WindSpeedDirection::GetWindSpeedAndDirection(DataResult &data_result)
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        // uint16_t buf[2] = {0};

        // result = _modbus_rtu_ptr->ReadMultipleRegisters(0x0B07, 2, buf);
        // if (!result.first)
        // {
        //     return result;
        // }
        // position = buf[0] | buf[1] << 16;
        // // position = *reinterpret_cast<int32_t*>(buf);

        return std::make_pair(true, 0);
    }

}