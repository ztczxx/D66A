#ifndef __HR_SERVO_HPP__
#define __HR_SERVO_HPP__

#include <string>
#include <cstdint>
#include <hr_modbus_rtu.hpp>
#include <iostream>
namespace hr::device
{

    class Servo
    {

    private:
        uint16_t servo_id_;
        std::string port_type_;
        std::string port_name_;

    public:
        Servo(uint16_t servo_id, std::string &port_type, std::string &port_name) : servo_id_(servo_id), port_type_(port_type), port_name_(port_name)
        {
        }
        virtual ~Servo() {}

        uint16_t GetServoId()
        {
            return servo_id_;
        }

        const std::string &GetPortType()
        {
            return port_type_;
        }

        const std::string &GetPortName()
        {
            return port_name_;
        }
        // virtual std::string GetType() ;
        // 读取伺服状态
        // std::pair<bool,int> ReadStatus(ServoStatus *status);

        // 读取VDO值
        virtual std::pair<bool, int> ReadVdo(uint16_t &vdo_value) = 0;

        // // 设置位置
        // std::pair<bool, int> SetPosition(int32_t position, uint16_t speed, uint16_t acc_time);

        // 获取当前位置
        virtual std::pair<bool, int> GetRealtimePosition(int32_t &position) = 0;
        // 获得当前位置

        // 获取当前速度
        virtual std::pair<bool, int> GetRealtimeSpeed(int16_t &speed) = 0;

        // 获取当前扭矩
        virtual std::pair<bool, int> GetRealtimeTorque(int16_t &torque) = 0;

        // 获得 vdio
        virtual std::pair<bool, int> GetDi(uint16_t &di) = 0;

        // 获取故障码
        virtual std::pair<bool, int> GetFaultCode(uint16_t &fault_code) = 0;

        // 运行到指定位置
        virtual std::pair<bool, int> RunToPosition(int32_t position, uint16_t speed, uint16_t acc_time) = 0;

        // 设置VDI值
        virtual std::pair<bool, int> SetVdi(uint16_t vdi) = 0;

        // 设置软复位
        virtual std::pair<bool, int> SetSoftReset() = 0;

        // 设置故障复位
        virtual std::pair<bool, int> SetFaultReset() = 0;

        // 设置零位
        virtual std::pair<bool, int> SetZeroPosition(uint16_t set_value) = 0;

        // 运行转矩模式
        virtual std::pair<bool, int> RunTorque(int8_t torque) = 0;

        // 伺服停止(还在使能状态)
        virtual std::pair<bool, int> Stop() = 0;
        // 伺服失能
        virtual std::pair<bool, int> Disable() = 0;
    };

}

#endif // __HR_SERVO_HPP__