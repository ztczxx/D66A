#pragma once

#include <string>
#include <cstdint>
#include <hr_modbus_rtu.hpp>
#include "hr_servo.hpp"

namespace hr::device
{

    class ModbusRtuServo : public Servo
    {

    public:
        struct Config
        {
            uint16_t id;
            std::string name;
            std::string port_type;
            std::string port_name;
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
        ModbusRtuServo() = delete;
        ModbusRtuServo(Config &config, std::shared_ptr<ModbusRtu> modbus_rtu) : Servo(config.id, config.port_type, config.port_name), _config_ptr(std::make_shared<Config>(config)), _modbus_rtu_ptr(modbus_rtu) {}
        ~ModbusRtuServo() {}

        const std::shared_ptr<Config> GetConfig() const { return _config_ptr; }

        // 读取伺服状态
        // std::pair<bool,int> ReadStatus(ServoStatus *status);

        // 读取VDO值
        std::pair<bool, int> ReadVdo(uint16_t &vdo_value);

        // // 设置位置
        // std::pair<bool, int> SetPosition(int32_t position, uint16_t speed, uint16_t acc_time);

        // 获取当前位置
        std::pair<bool, int> GetRealtimePosition(int32_t &position);

        // 获取当前速度
        std::pair<bool, int> GetRealtimeSpeed(int16_t &speed);

        // 获取当前扭矩
        std::pair<bool, int> GetRealtimeTorque(int16_t &torque);

        // 获得 di
        std::pair<bool, int> GetDi(uint16_t &di);

        // 获取故障码
        std::pair<bool, int> GetFaultCode(uint16_t &fault_code);

        // 运行到指定位置
        std::pair<bool, int> RunToPosition(int32_t position, uint16_t speed, uint16_t acc_time);

        // 设置VDI值
        std::pair<bool, int> SetVdi(uint16_t vdi);

        // 设置软复位
        std::pair<bool, int> SetSoftReset();

        // 设置故障复位
        std::pair<bool, int> SetFaultReset();

        // 设置零位
        std::pair<bool, int> SetZeroPosition(uint16_t set_value);

        // 运行转矩模式
        std::pair<bool, int> RunTorque(int8_t torque);

        // 停止
        std::pair<bool, int> Stop();

        // 失能
        std::pair<bool, int> Disable();

        // 获得接口锁
        std::shared_ptr<std::mutex> UnSafeGetMutex();

        // 设置目标位置(不安全 使用他需要获得锁，在当前上下文锁住)
        std::pair<bool, int> UnSafeSetPosition(int32_t position, uint16_t speed, uint16_t acc_time);

        // 执行目标位置(不安全 使用他需要获得锁，在当前上下文锁住)
        std::pair<bool, int> UnSafeRunToPosition();
    };

}
