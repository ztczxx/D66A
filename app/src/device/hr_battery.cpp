#include "hr_battery.hpp"

namespace hr::device
{
    // 电池组内所有电池
    std::pair<bool, int> BatteryGroup::ReadBatteries(std::unordered_map<uint16_t, Battery> &batteries)
    {

        if (!_config_ptr->is_enable)
        {
            return std::make_pair(true, 0);
        }

        // _modbus_rtu_ptr->SetDebug(true);

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        uint16_t buf[30] = {0};

        result = _modbus_rtu_ptr->ReadMultipleRegisters(_config_ptr->register_address, _config_ptr->_battery_infos.size() * 6, buf, hr::device::ModbusRtu::Timeout{(20), (50), (500)});
        if (!result.first)
        {
            return result;
        }
        auto ts = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
        for (int i = 0; i < _config_ptr->_battery_infos.size(); i++)
        {
            Battery battery;
            int base_index = i * 6;
            // 0号能不能改到最后一个状态码里
            battery.communication_status = buf[base_index + 0];
            battery.voltage = buf[base_index + 1];
            battery.current = buf[base_index + 2];
            battery.temperature = buf[base_index + 3];
            battery.level = buf[base_index + 4];
            battery.status_code = buf[base_index + 5];
            battery.id = _config_ptr->_battery_infos[i]._id;
            battery.name = _config_ptr->_battery_infos[i].name;
            battery.valid = _config_ptr->_battery_infos[i].is_enable;
            battery.owners = _config_ptr->_battery_infos[i].owners;
            battery.storage_cycle = -1;
            battery.ts = ts;
            batteries.emplace(battery.id, battery);
        }

        return std::make_pair(true, 0);
    }

    // 读取存储周期
    std::pair<bool, int> BatteryGroup::ReadStorageCycle(int16_t &storage_cycle)
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        uint16_t data = -1;
        result = _modbus_rtu_ptr->ReadSingleRegister(0x3000, data);
        if (!result.first)
        {
            return result;
        }

        storage_cycle = static_cast<int16_t>(data);

        return std::make_pair(true, 0);
    }
    // 写存储周期
    std::pair<bool, int> BatteryGroup::WriteStorageCycle(int16_t storage_cycle)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        result = _modbus_rtu_ptr->WriteSingleRegister(0x3000, storage_cycle);
        if (!result.first)
        {
            return result;
        }

        return std::make_pair(true, 0);
    }

    // 电池舱读所有电池
    std::pair<bool, int> BatteryCabin::ReadBatteries(std::unordered_map<uint16_t, Battery> &batteries, bool is_clear)
    {
        if (is_clear)
        {
            batteries.clear();
        }

        std::pair<bool, int> result = std::make_pair(true, 0);

        for (auto &batteryGroup : _batteryGroups)
        {
            int16_t storage_cycle = -1;
            std::pair<bool, int> res = batteryGroup.second->ReadStorageCycle(storage_cycle); // 读取存储周期
            std::unordered_map<uint16_t, Battery> bts;
            res = batteryGroup.second->ReadBatteries(bts); // 读电池数据
            if (!res.first)
            {
                result = res;
                continue;
            }

            for(auto &battery : bts){
                battery.second.storage_cycle = storage_cycle;
            }

            // 添加到电池组中
            batteries.merge(bts);
        }

        return result;
    }
}