#pragma once

#include "hr_modbus_rtu.hpp"

namespace hr::device
{
    class WindSpeedDirection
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
            int16_t speed;
            int16_t direction;
        };

    private:
        std::shared_ptr<Config> _config_ptr;
        std::shared_ptr<ModbusRtu> _modbus_rtu_ptr;
        std::pair<bool, int> _SetSlaveAddress()
        {
            return _modbus_rtu_ptr->SetSlaveAddress(_config_ptr->slave_id);
        }

    public:
        WindSpeedDirection(Config &config, std::shared_ptr<ModbusRtu> modbus_rtu) : _config_ptr(std::make_shared<Config>(config)), _modbus_rtu_ptr(modbus_rtu) {}

        // 获取配置信息
        const std::shared_ptr<Config> GetConfig() const { return _config_ptr; }
        // 获取风速和风向
        std::pair<bool, int> GetWindSpeedAndDirection(DataResult &data_result);
    };
}