#include "hr_modbus_rtu_air_conditioning.hpp"
#include <iostream>
#include <fstream>
namespace hr::device
{
    hr::device::ModbusRtu::Timeout timeout = {300, 300, 1500};
    // // 设定温度
    // std::pair<bool, int> ModbusRtuAirConditioning::SetTargetTemperature(int16_t temperature)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     result = _modbus_rtu_ptr->WriteSingleRegister(0x400, temperature, timeout);
    //     return result;
    // }

    // // 读取设定的温度
    // std::pair<bool, int> ModbusRtuAirConditioning::ReadTargetTemperature(int16_t &temperature)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     uint16_t temp = 0;
    //     result = _modbus_rtu_ptr->ReadSingleRegister(0x400, temp, timeout);
    //     temperature = int16_t(temp);

    //     return result;
    // }

    // // 设定超温报警
    // std::pair<bool, int> ModbusRtuAirConditioning::SetTemperatureAlarm(int16_t alarm)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     return _modbus_rtu_ptr->WriteSingleRegister(0x401, alarm);
    // }

    // // 设定超温回差
    // std::pair<bool, int> ModbusRtuAirConditioning::SetTemperatureDifferential(int16_t differential)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     return _modbus_rtu_ptr->WriteSingleRegister(0x404, differential);
    // }

    std::pair<bool, int> ModbusRtuAirConditioning::ReadStatus(AirConditioning::Status &status)
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        uint16_t buf[10] = {0};

        result = _modbus_rtu_ptr->ReadMultipleRegisters(0x0000, 7, buf, timeout);

        if (!result.first)
        {
            return result;
        }

        status.cabinet_temperature = buf[6];
        status.freezing_point = buf[0];
        status.humidity = 0;

        return result;
    }

    // std::pair<bool, int> ModbusRtuAirConditioning::ReadAlarm(AirConditioning::Alarm &alarm)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     uint16_t buf[2] = {0};
    //     result = _modbus_rtu_ptr->ReadMultipleRegisters(0x801, 2, buf, timeout);

    //     if (!result.first)
    //     {
    //         return result;
    //     }

    //     alarm.status = buf[0];
    //     alarm.fault = buf[1];
    //     return result;
    // }

    // // 设置制冷上下限
    // std::pair<bool, int> ModbusRtuAirConditioning::SetCoolingLimit(uint16_t up_limit, uint16_t down_limit)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     uint16_t buf[2] = {down_limit, up_limit};
    //     return _modbus_rtu_ptr->WriteMultipleRegisters(0x403, buf, 2, timeout);
    // }
    // // 设定制热上下限
    // std::pair<bool, int> ModbusRtuAirConditioning::SetHeatingLimit(uint16_t up_limit, uint16_t down_limit)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     uint16_t buf[2] = {down_limit, up_limit};
    //     return _modbus_rtu_ptr->WriteMultipleRegisters(0x409, buf, 2, timeout);
    // }
    // // 读取温度上下限
    // std::pair<bool, int> ModbusRtuAirConditioning::ReadTemperatureLimit(AirConditioning::TemperatureLimit &limit)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     uint16_t buf[8] = {0};
    //     result = _modbus_rtu_ptr->ReadMultipleRegisters(0x403, 8, buf, timeout);
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     limit.cooling_down_limit = buf[0];
    //     limit.cooling_up_limit = buf[1];
    //     limit.heating_down_limit = buf[6];
    //     limit.heating_up_limit = buf[7];
    //     return result;
    // }

    // 读取温度回差
    std::pair<bool, int> ModbusRtuAirConditioning::ReadTemperatureDifferential(uint16_t &differential)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        // // 获得Tc 温度回差　地址　　0x404
        // uint16_t buf[1] = {0};
        // result = _modbus_rtu_ptr->ReadMultipleRegisters(0x404, 1, buf, timeout);
        // if (!result.first)
        // {
        //     return result;
        // }
        // differential = buf[0];
        differential = 0;
        return result;
    }

    std::pair<bool, int> ModbusRtuAirConditioning::ReadUs(uint16_t &us)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        uint16_t buf[1] = {0};
        result = _modbus_rtu_ptr->ReadMultipleRegisters(0x500 + 0x1a, 1, buf, timeout);
        if (!result.first)
        {
            return result;
        }
        us = buf[0];
        return result;
    }

    // // 设置制冷点
    // std::pair<bool, int> ModbusRtuAirConditioning::SetCoolingPoint(uint16_t point, uint16_t differential)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     // // 打开一个文件
    //     // std::ofstream file("0x404.txt");
    //     // if (!file.is_open())
    //     // {
    //     //     std::cerr << "无法打开文件" << std::endl;
    //     //     return std::make_pair(false, -1);
    //     // }
    //     // file << "设定温度:" << point << std::endl;
    //     // // 　制冷点　=　　point - buf[0] - 1;
    //     // uint16_t tmp_point = point - differential - 1;
    //     // // 计算后值
    //     // file << "计算后值:" << tmp_point << std::endl;
    //     // file << "0x400 设定温度:" << tmp_point * 10 << std::endl;
    //     uint16_t tmp_point = point - differential - 1;
    //     // 写ts 0x400
    //     result = _modbus_rtu_ptr->WriteSingleRegister(0x400, tmp_point * 10, timeout);
    //     // if (result.first)
    //     // {
    //     //     file << "写ts 0x400 成功" << std::endl;
    //     // }
    //     // else
    //     // {
    //     //     file << "写ts 0x400 失败" << std::endl;
    //     // }
    //     // file.close();
    //     return result;
    // }
    // 设置制热起点
    // std::pair<bool, int> ModbusRtuAirConditioning::SetHeatingStartPoint(uint16_t point)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     // us 等于point
    //     return _modbus_rtu_ptr->WriteSingleRegister(0x408, point * 10, timeout);
    // }
    // // 　设置制热结束点
    // std::pair<bool, int> ModbusRtuAirConditioning::SetHeatingEndPoint(uint16_t point)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     // 获得Tc 温度回差　地址　　0x404
    //     uint16_t buf[1] = {0};
    //     std::pair<bool, int> result = _modbus_rtu_ptr->ReadSingleRegister(0x404, buf[0], timeout);
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     uint16_t tmp_point = point + buf[0] / 10.0 + 2;
    //     return _modbus_rtu_ptr->WriteSingleRegister(0x409, tmp_point * 10, timeout);
    // }

    // // 设置除湿点
    // std::pair<bool, int> ModbusRtuAirConditioning::SetDehumidificationPoint(uint16_t point)
    // {
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
    //     return _modbus_rtu_ptr->WriteSingleRegister(0x40A, point * 10, timeout);
    // }
    // 设定制冷点
    std::pair<bool, int> ModbusRtuAirConditioning::SetCoolingTemperature(uint16_t temperature)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        // // 打开一个文件
        // std::ofstream file("0x404.txt");
        // if (!file.is_open())
        // {
        //     std::cerr << "无法打开文件" << std::endl;
        //     return std::make_pair(false, -1);
        // }
        // file << "设定温度:" << point << std::endl;
        // // 　制冷点　=　　point - buf[0] - 1;
        // uint16_t tmp_point = point - differential - 1;
        // // 计算后值
        // file << "计算后值:" << tmp_point << std::endl;
        // file << "0x400 设定温度:" << tmp_point * 10 << std::endl;
        // uint16_t tmp_point = point - differential - 1;
        // 写ts 0x400
        result = _modbus_rtu_ptr->WriteSingleRegister(0x400, temperature, timeout);
        // if (result.first)
        // {
        //     file << "写ts 0x400 成功" << std::endl;
        // }
        // else
        // {
        //     file << "写ts 0x400 失败" << std::endl;
        // }
        // file.close();
        return result;
    }
    // 设定制热点
    std::pair<bool, int> ModbusRtuAirConditioning::SetHeatingTemperature(uint16_t temperature)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        // // 获得Tc 温度回差　地址　　0x404
        // uint16_t buf[2] = {};
        // std::pair<bool, int> result = _modbus_rtu_ptr->ReadSingleRegister(0x404, buf[0], timeout);
        // if (!result.first)
        // {
        //     return result;
        // }
        // uint16_t tmp_point = temperature + differential + 2;
        // buf[0] = temperature * 10;
        // buf[1] = tmp_point * 10;

        return _modbus_rtu_ptr->WriteSingleRegister(0x500 + 0x1a, temperature, timeout);
    }

    std::pair<bool, int> ModbusRtuAirConditioning::SetHeatingTemperatureEnd(uint16_t temperature, uint16_t differential)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        // // 获得Tc 温度回差　地址　　0x404
        // uint16_t buf[2] = {};
        // std::pair<bool, int> result = _modbus_rtu_ptr->ReadSingleRegister(0x404, buf[0], timeout);
        // if (!result.first)
        // {
        //     return result;
        // }
        // uint16_t tmp_point = temperature + differential + 2;
        // buf[0] = temperature * 10;
        // buf[1] = tmp_point * 10;

        return _modbus_rtu_ptr->WriteSingleRegister(0x500 + 0x1b, (temperature + differential), timeout);
    }

    std::pair<bool, int> ModbusRtuAirConditioning::ReadTemperatureSetting(TemperatureSetting &setting)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        uint16_t buf[11] = {0};
        result = _modbus_rtu_ptr->ReadMultipleRegisters(0x400, 1, buf, timeout);
        if (!result.first)
        {
            return result;
        }

        setting.TS = buf[0];
        result = _modbus_rtu_ptr->ReadMultipleRegisters(0x500 + 0x1a, 2, buf, timeout);
        if (!result.first)
        {
            return result;
        }

        setting.TB = 0; // buf[1];
        setting.T1 = 0; // buf[2];
        setting.T2 = 0; // buf[3];
        setting.TC = 0; // 5;//buf[4];
        setting.C0 = 0; // buf[5];
        setting.TA = 0; // buf[6];
        setting.DS = 0; // buf[7];
        setting.US = buf[0];
        setting.UD = buf[1];
        setting.T0 = 0; // buf[10];
        setting.cooling_temperature = 11;
        setting.heating_temperature = 12;
        return result;
    }

}
