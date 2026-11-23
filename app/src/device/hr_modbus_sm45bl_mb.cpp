
#include "hr_modbus_sm45bl_mb.hpp"
#include <iostream>

namespace hr::device
{

    // 运行到角度
    std::pair<bool, int> ModbusRtuSM45BL::RunToAngle(int16_t angle, uint16_t acc, uint16_t speed, int16_t torque_percent)
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        int16_t buf[5] = {0};

        buf[0] = angle;
        buf[1] = 1;
        buf[2] = acc;
        buf[3] = speed;
        buf[4] = torque_percent;
        hr::device::ModbusRtu::Timeout timeout = hr::device::ModbusRtu::Timeout{(300), (100), (500)};

        result = _modbus_rtu_ptr->WriteMultipleRegisters(0x80, (uint16_t *)buf, 5, timeout);
        usleep(10 * 1000);
        return result;
    }

    // 获得舵机状态
    std::pair<bool, int> ModbusRtuSM45BL::GetStatus(Status &status)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        int16_t buf[2] = {0};
        hr::device::ModbusRtu::Timeout timeout = hr::device::ModbusRtu::Timeout{(300), (100), (500)};

        result = _modbus_rtu_ptr->ReadMultipleRegisters(0x100, 2, (uint16_t *)buf, timeout);
        status.status = buf[0];
        status.angle = buf[1];
        usleep(10 * 1000);
        return result;
    }

    std::pair<bool, int> ModbusRtuSM45BL::SetOrigin()
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        // 设置原点
        return _modbus_rtu_ptr->WriteSingleRegister(0x86, 4);

        // // 读取当前角度
        // int16_t tmp_value;
        // uint16_t lock_val = 0;
        // result = _modbus_rtu_ptr->ReadMultipleRegisters(0x101, 1, (uint16_t *)&tmp_value);
        // if (!result.first)
        // {
        //     return result;
        // }
        // tmp_value = -(2048 - tmp_value);
        // // tmp_value -= 2048;

        // lock_val = 0;
        // // 关闭锁
        // result = _modbus_rtu_ptr->WriteMultipleRegisters(0x85, &lock_val, 1);
        // if (!result.first)
        // {
        //     return result;
        // }

        // // 设置校准值
        // return _modbus_rtu_ptr->WriteMultipleRegisters(0xF, (uint16_t *)&tmp_value, 1);
        // if (!result.first)
        // {
        //     return result;
        // }

        // // 设置锁
        // lock_val = 1;
        // return _modbus_rtu_ptr->WriteMultipleRegisters(0x85, (uint16_t *)&lock_val, 1);
    }

    // 扭矩开关
    std::pair<bool, int> ModbusRtuSM45BL::EnableTorque(uint16_t val)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        val = val ? 1 : 0;

        return _modbus_rtu_ptr->WriteMultipleRegisters(0x81, (uint16_t *)&val, 1);
    }

}
