#include "hr_temperature_humidity.hpp"

namespace hr::device
{
    std::pair<bool, int> TemperatureHumidity::GetTemperatureAndHumidity(DataResult &data_result)
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        uint16_t buf[2] = {0};

        result = _modbus_rtu_ptr->ReadMultipleRegisters(0x00, 2, buf);
        if (!result.first)
        {
            return result;
        }
        
        data_result.humidity = buf[0];
        data_result.temperature = buf[1];

        return std::make_pair(true, 0);
    }
}