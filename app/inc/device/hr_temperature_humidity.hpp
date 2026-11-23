#pragma once

#include "hr_modbus_rtu.hpp"
namespace hr::device
{
    class TemperatureHumidity
    {
    public:
        struct Config
        {
            uint16_t id;
            std::string name;
            std::string port_name;
            uint8_t slave_id;
        };

        struct DataResult
        {
            // 温度度
            int16_t temperature;
            // 湿度
            int16_t humidity;
        };

    private:
        std::shared_ptr<Config> _config_ptr;
        std::shared_ptr<ModbusRtu> _modbus_rtu_ptr;
        std::pair<bool, int> _SetSlaveAddress()
        {
            return _modbus_rtu_ptr->SetSlaveAddress(_config_ptr->slave_id);
        }

    public:
        TemperatureHumidity(Config &config, std::shared_ptr<ModbusRtu> modbus_rtu) : _config_ptr(std::make_shared<Config>(config)), _modbus_rtu_ptr(modbus_rtu) {}

        // 获取配置
        const std::shared_ptr<Config> GetConfig() const { return _config_ptr; }
        // 获取温度和湿度
        std::pair<bool, int> GetTemperatureAndHumidity(DataResult &result);
    };
}