#include "hr_modbus_rtu_servo.hpp"

namespace hr::device
{

#define VDI_SERVO_ENABLE 0          // 伺服使能
#define VDI_MULTI_POSITION_ENABLE 1 // 多段位置指令使能
#define VDI_WRITE_INTERRUPT 2       // 写入指令产生中断
#define VDI_MODE_SWITCH 3           // 模式切换 1-位置模式 0-转矩模式

#define SET_VDI(vdi_value) _modbus_rtu_ptr->WriteSingleRegister(0x3100, (vdi_value));
    // 读取VDO值
    std::pair<bool, int> ModbusRtuServo::ReadVdo(uint16_t &vdo_value)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        return _modbus_rtu_ptr->ReadSingleRegister(0x1720, vdo_value);
    }

    // // 设置位置
    // std::pair<bool, int> ModbusRtuServo::SetPosition(int32_t position, uint16_t speed, uint16_t acc_time)
    // {

    //     // 锁定对象
    //     std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

    //     std::pair<bool, int> result = _SetSlaveAddress();
    //     if (!result.first)
    //     {
    //         return result;
    //     }
    //     uint16_t buf[4] = {0};
    //     buf[0] = position & 0xFFFF;
    //     buf[1] = (position >> 16) & 0xFFFF;
    //     buf[2] = speed;
    //     buf[3] = acc_time;

    //     return _modbus_rtu_ptr->WriteMultipleRegisters(0x110c, buf, 4);
    // }

    // 获取当前位置
    std::pair<bool, int> ModbusRtuServo::GetRealtimePosition(int32_t &position)
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        uint16_t buf[2] = {0};

        result = _modbus_rtu_ptr->ReadMultipleRegisters(0x0B07, 2, buf);
        if (!result.first)
        {
            return result;
        }
        position = buf[0] | buf[1] << 16;
        // position = *reinterpret_cast<int32_t*>(buf);

        return std::make_pair(true, 0);
    }

    // 获取当前速度
    std::pair<bool, int> ModbusRtuServo::GetRealtimeSpeed(int16_t &speed)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        return _modbus_rtu_ptr->ReadMultipleRegisters(0x0B00, 1, (uint16_t *)&speed);
    }

    // 获取当前扭矩
    std::pair<bool, int> ModbusRtuServo::GetRealtimeTorque(int16_t &torque)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        return _modbus_rtu_ptr->ReadMultipleRegisters(0x0B02, 1, (uint16_t *)&torque);
    }

    // 获得 di
    std::pair<bool, int> ModbusRtuServo::GetDi(uint16_t &di)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        return _modbus_rtu_ptr->ReadMultipleRegisters(0x3004, 1, &di);
    }

    // 获取故障码
    std::pair<bool, int> ModbusRtuServo::GetFaultCode(uint16_t &fault_code)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        return _modbus_rtu_ptr->ReadMultipleRegisters(0x0B2D, 1, (uint16_t *)&fault_code);
    }

    // 运行到指定位置
    std::pair<bool, int> ModbusRtuServo::RunToPosition(int32_t position, uint16_t speed, uint16_t acc_time)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        uint16_t vdi = 0;
        // // 设置vdi 为 0
        // uint16_t vdi = 0;
        // result = SET_VDI(vdi);
        // if (!result.first)
        // {
        //     return result;
        // }

        // 设置使能加 位置模式(多段位处于关闭状态)
        vdi = (1 << VDI_SERVO_ENABLE) + (1 << VDI_MODE_SWITCH);
        result = SET_VDI(vdi);
        if (!result.first)
        {
            return result;
        }

        // 设置位置与速度
        uint16_t buf[4] = {0};
        buf[0] = position & 0xFFFF;
        buf[1] = (position >> 16) & 0xFFFF;
        buf[2] = speed;
        buf[3] = acc_time;
        result = _modbus_rtu_ptr->WriteMultipleRegisters(0x110c, buf, 4);
        if (!result.first)
        {
            return result;
        }
        // 设置vdi
        vdi = (1 << VDI_SERVO_ENABLE) + (1 << VDI_MULTI_POSITION_ENABLE) + (1 << VDI_WRITE_INTERRUPT) + (1 << VDI_MODE_SWITCH);
        return SET_VDI(vdi);
    }

    // 设置VDI值
    std::pair<bool, int> ModbusRtuServo::SetVdi(uint16_t vdi)
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        return _modbus_rtu_ptr->WriteSingleRegister(0x3100, vdi);
    }

    // 设置软复位
    std::pair<bool, int> ModbusRtuServo::SetSoftReset()
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        // 设置vdi 为 0
        result = SET_VDI(0);
        if (!result.first)
        {
            return result;
        }
        // 软复位
        return _modbus_rtu_ptr->WriteSingleRegister(0x0D00, 1);
    }

    // 设置故障复位
    std::pair<bool, int> ModbusRtuServo::SetFaultReset()
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        // 设置vdi 为 0
        result = SET_VDI(0);
        if (!result.first)
        {
            return result;
        }
        // 故障复位
        return _modbus_rtu_ptr->WriteSingleRegister(0x0D01, 1);
    }

    // 设置零位
    std::pair<bool, int> ModbusRtuServo::SetZeroPosition(uint16_t set_value)
    {

        // 设定值只允许以下几种
        // 0：关闭原点复归功能；
        // 1：通过DI输入HomingStart信号来使能原点复归功能；
        // 2：通过DI输入HomingStart信号使能电气回原点功能；
        // 3：上电后立即启动原点复归；
        // 4：立即进行原点复归
        // 5：启动电气回零命令
        // 6：以当前位置为原点
        // 8：以DI触发的位置为原点

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        return _modbus_rtu_ptr->WriteSingleRegister(0x051E, set_value);
    }

    // 运行转矩模式
    std::pair<bool, int> ModbusRtuServo::RunTorque(int8_t torque)
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        // 设置vdi 为 0
        result = SET_VDI(0);
        if (!result.first)
        {
            return result;
        }

        // 设置转矩
        int32_t torque_32 = torque * 1000;
        uint16_t buf[2] = {0};
        buf[0] = torque_32 & 0xFFFF;
        buf[1] = (torque_32 >> 16) & 0xFFFF;
        result = _modbus_rtu_ptr->WriteMultipleRegisters(0x310B, buf, 2);
        if (!result.first)
        {
            return result;
        }
        // 设置　vdi
        return SET_VDI((1 << VDI_SERVO_ENABLE));
    }

    // 停止
    std::pair<bool, int> ModbusRtuServo::Stop()
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        // 设置vdi 为 0
        uint16_t vdi = 0;
        result = SET_VDI(vdi);
        if (!result.first)
        {
            return result;
        }

        // 设置vdi
        vdi = (1 << VDI_SERVO_ENABLE) /* + (1 << VDI_MULTI_POSITION_ENABLE) + (1 << VDI_WRITE_INTERRUPT)*/ + (1 << VDI_MODE_SWITCH);
        return SET_VDI(vdi);
    }

    std::pair<bool, int> ModbusRtuServo::Disable()
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        // 设置vdi 为 0
        uint16_t vdi = 0;
        result = SET_VDI(vdi);
        if (!result.first)
        {
            return result;
        }

        // 设置vdi
        vdi = (1 << VDI_MODE_SWITCH);
        return SET_VDI(vdi);
    }

    // 获得接口锁
    std::shared_ptr<std::mutex> ModbusRtuServo::UnSafeGetMutex()
    {
        return _modbus_rtu_ptr->GetMutex();
    }

    // 设置位置
    std::pair<bool, int> ModbusRtuServo::UnSafeSetPosition(int32_t position, uint16_t speed, uint16_t acc_time)
    {

        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }

        // 设置vdi 为 0
        uint16_t vdi = 0;
        result = SET_VDI(vdi);
        if (!result.first)
        {
            return result;
        }

        // 设置位置与速度
        uint16_t buf[4] = {0};
        buf[0] = position & 0xFFFF;
        buf[1] = (position >> 16) & 0xFFFF;
        buf[2] = speed;
        buf[3] = acc_time;
        return _modbus_rtu_ptr->WriteMultipleRegisters(0x110c, buf, 4);
    }

    // 执行目标位置(不安全 使用他需要获得锁，在当前上下文锁住)
    std::pair<bool, int> ModbusRtuServo::UnSafeRunToPosition()
    {
        // 设置vdi
        uint16_t vdi = (1 << VDI_SERVO_ENABLE) + (1 << VDI_MULTI_POSITION_ENABLE) + (1 << VDI_WRITE_INTERRUPT) + (1 << VDI_MODE_SWITCH);
        return SET_VDI(vdi);
    }
}