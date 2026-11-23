#ifndef __HR_BATTERY_CABIN_HPP__
#define __HR_BATTERY_CABIN_HPP__

#include <unordered_map>
#include <cstdint>
#include <hr_config.hpp>
#include "hr_modbus_rtu.hpp"

namespace hr::device
{

    // 电池数据
    struct Battery
    {

        int id;
        std::string name;
        bool valid;
        std::vector<std::string> owners; ///< 电池拥有者
        uint16_t communication_status;   ///< 通信状态
        uint16_t level;                  ///< 电量百分比
        int16_t temperature;             ///< 温度值 电池后一位小数　　-500 - 1000
        int16_t current;                 ///< 充电电流值 ma
        uint16_t voltage;                ///< 电压值 mv
        uint16_t status_code;            ///< 状态码
        int16_t storage_cycle;            ///< 存储周期 最大 90  最小1 如果负数为错误
        int64_t ts;

        // // 获取充电状态　0 1 位
        // uint16_t GetChargeStatus() const
        // {
        //     return status_code & 0x03;
        // }

        // // 控制板通讯异常
        // bool IsControlBoardError() const
        // {
        //     return (status_code > 0x04) & 0x01 ? true : false;
        // }

        // // 仓内是否有电池　３位
        // bool HasBattery() const
        // {
        //     return ((status_code >> 3) & 0x01) == 1 ? true : false;
        // }

        // // 电池插入是否到位 4位
        // bool IsBatteryIn() const
        // {
        //     return ((status_code >> 4) & 0x01) == 1 ? true : false;
        // }

        // // 获取电池温度状态 5 6 位
        // uint16_t GetTemperatureStatus() const
        // {
        //     return (status_code >> 5) & 0x03;
        // }

        // // 获取电池状态 7 位
        // bool IsBatteryOk() const
        // {
        //     return (status_code >> 7) & 0x01 ? true : false;
        // }

        // 是否属于某个所有者
        bool IsBelongToOwner(const std::string &owner) const
        {
            std::vector<std::string>::const_iterator it;
            it = std::find(owners.begin(), owners.end(), owner);
            return (it != owners.end()) ? true : false;
        }

        std::string &Name()
        {
            return name;
        }
    };
    // 电池组
    class BatteryGroup
    {
    public:
        // 电池信息来自配置文件　确定电池是否开启，电池可用于左还是右，电池ＩＤ
        struct BatteryInfo
        {
            uint16_t _id;
            std::string name;
            bool is_enable;
            std::vector<std::string> owners; // left right
        };
        struct Config
        {
            uint16_t id;
            std::string name;
            std::string serial_name;
            uint8_t slave_id;
            uint16_t register_address;
            bool is_enable;
            std::vector<BatteryInfo> _battery_infos; // 用来判断电池是左右　是否启用等
        };

    private:
        std::shared_ptr<Config> _config_ptr;
        std::shared_ptr<ModbusRtu> _modbus_rtu_ptr;
        std::pair<bool, int> _SetSlaveAddress()
        {

            return _modbus_rtu_ptr->SetSlaveAddress(_config_ptr->slave_id);
        }

    public:
        BatteryGroup() = delete;
        BatteryGroup(Config &config, std::shared_ptr<ModbusRtu> modbus_rtu) : _config_ptr(std::make_shared<Config>(config)), _modbus_rtu_ptr(modbus_rtu) {}
        ~BatteryGroup() {}

        const std::shared_ptr<Config> GetConfig() const { return _config_ptr; }

        std::pair<bool, int> ReadBatteries(std::unordered_map<uint16_t, Battery> &batteries);
        std::pair<bool, int> ReadStorageCycle(int16_t &storage_cycle);
        std::pair<bool, int> WriteStorageCycle(int16_t storage_cycle);
    };
    // 电池舱
    class BatteryCabin
    {
    public:
    private:
        std::unordered_map<uint16_t, std::shared_ptr<BatteryGroup>> _batteryGroups;

    public:
        BatteryCabin() = delete;
        BatteryCabin(std::unordered_map<uint16_t, std::shared_ptr<BatteryGroup>> batteryGroups) : _batteryGroups(batteryGroups) {}

        const std::unordered_map<uint16_t, std::shared_ptr<BatteryGroup>> GetBatterGroups() const
        {
            return _batteryGroups;
        }

        std::pair<bool, int> ReadBatteries(std::unordered_map<uint16_t, Battery> &batteries, bool is_clear = true);
    };

}

#endif // __HR_BATTERY_HPP__