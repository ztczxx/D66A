#pragma once
#include <string>
#include <cstdint>
#include <hr_modbus_rtu.hpp>
#include "hr_air_conditioning.hpp"

namespace hr::device
{

    // modbus 空调
    class ModbusRtuAirConditioning : public AirConditioning
    {

    public:
        struct Config
        {
            uint16_t id;
            std::string name;
            std::string serial_name;
            uint8_t slave_id;
            bool is_enable;
        };

    private:
        std::shared_ptr<Config> _config_ptr;
        std::shared_ptr<ModbusRtu> _modbus_rtu_ptr;
        std::pair<bool, int> _SetSlaveAddress()
        {
            return _modbus_rtu_ptr->SetSlaveAddress(_config_ptr->slave_id);
        }

    public:
        ModbusRtuAirConditioning() = delete;
        ModbusRtuAirConditioning(Config &config, std::shared_ptr<ModbusRtu> modbus_rtu) : AirConditioning(config.name), _config_ptr(std::make_shared<Config>(config)), _modbus_rtu_ptr(modbus_rtu) {}
        ~ModbusRtuAirConditioning() {}

        const std::shared_ptr<Config> GetConfig() const { return _config_ptr; }

        // // 设定温度
        // std::pair<bool, int> SetTargetTemperature(int16_t temperature);
        // // 读取设定的温度
        // std::pair<bool, int> ReadTargetTemperature(int16_t &temperature);
        // // 设定超温报警
        // std::pair<bool, int> SetTemperatureAlarm(int16_t alarm);
        // 设定温度回差
        // std::pair<bool, int> SetTemperatureDifferential(int16_t differential);
        // 读取运行状态信息
        std::pair<bool, int> ReadStatus(AirConditioning::Status &status);
        // // 读取报警信息
        // std::pair<bool, int> ReadAlarm(AirConditioning::Alarm &alarm);

        // // 设置制冷上下限
        // std::pair<bool, int> SetCoolingLimit(uint16_t up_limit, uint16_t down_limit);
        // // 设定制热上下限
        // std::pair<bool, int> SetHeatingLimit(uint16_t up_limit, uint16_t down_limit);
        // // 读取温度上下限
        // std::pair<bool, int> ReadTemperatureLimit(AirConditioning::TemperatureLimit &limit);

        // 读取温度回差
        std::pair<bool, int> ReadTemperatureDifferential(uint16_t &differential);
        // 读取us
        std::pair<bool, int> ReadUs(uint16_t &us);
        // // 设置制冷点
        // std::pair<bool, int> SetCoolingPoint(uint16_t point, uint16_t differential);
        // 设置制热起点
        // std::pair<bool, int> SetHeatingStartPoint(uint16_t point);
        // // 　设置制热结束点
        // std::pair<bool, int> SetHeatingEndPoint(uint16_t point);
        // // 设置除湿点
        // std::pair<bool, int> SetDehumidificationPoint(uint16_t point);
        // 设定制冷点
        std::pair<bool, int> SetCoolingTemperature(uint16_t temperature);
        // 设定制热起点
        std::pair<bool, int> SetHeatingTemperature(uint16_t temperature);
        std::pair<bool, int> SetHeatingTemperatureEnd(uint16_t temperature, uint16_t differential);
        // 温度设置信息
        std::pair<bool, int> ReadTemperatureSetting(TemperatureSetting &setting);
    };

}