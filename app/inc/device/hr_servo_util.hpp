#pragma once
#include "hr_servo.hpp"
#include <unordered_map>
#include <functional>

namespace hr::device
{
    class ServoUtil
    {

    public:
        struct ServoPosition
        {
            uint16_t servo_id;
            int32_t position;
            uint16_t speed;
            uint16_t acc_time;
        };

    public:
        static int GetRealtimePosition(std::shared_ptr<hr::device::Servo> servo, int32_t &pos, uint8_t retry_count);

        static int GetRealtimeSpeed(std::shared_ptr<hr::device::Servo> servo, int16_t &speed, uint8_t retry_count);

        static int GetFaultCode(std::shared_ptr<hr::device::Servo> servo, uint16_t &fault_code, uint8_t retry_count);

        static int GetRealtimeTorque(std::shared_ptr<hr::device::Servo> servo, int16_t &torque, uint8_t retry_count);

        static int GetDi(std::shared_ptr<hr::device::Servo> servo, uint16_t &di, uint8_t retry_count);

        static int GetRealtimePosition(int16_t servo_id, int32_t &pos, uint8_t retry_count, uint64_t timeout_ms, const int &signal);

        static int GetRealtimeTorque(int16_t servo_id, int16_t &torque, uint8_t retry_count, uint64_t timeout_ms, const int &signal);

        // 伺服运行到点 servo_id:伺服id, position:目标位置, speed:速度, acc_time:加速度, retry_count:重试次数, timeout_ms:超时时间, signal:信号量
        static int ServoRunToPosition(int16_t servo_id,int32_t position,uint16_t speed,uint16_t acc_time,uint16_t retry_count,uint64_t timeout_ms, const int &signal);
        // 等待伺服到点 servo_id:伺服id, position:目标位置, tolerance:容差, retry_count:重试次数, timeout_ms:超时时间, signal:信号量
        static int WaitServoPosition(int16_t servo_id,int32_t position,int32_t tolerance,uint16_t retry_count,uint64_t timeout_ms,const int &signal);
        // 等待伺服到力矩
        static int WaitServoTorque(int16_t servo_id,int16_t torque,uint16_t tolerance,uint16_t retry_count,uint64_t timeout_ms,const int &signal);
        // 伺服运行力矩 servo_id:伺服id, torque:力矩, retry_count:重试次数, timeout_ms:超时时间, signal:信号量
        static int ServoRunTorque(int16_t servo_id,int32_t torque,uint16_t retry_count,uint64_t timeout_ms, const int &signal);
        static int ServoStop(std::shared_ptr<hr::device::Servo> servo, uint8_t retry_count); 
        static int ServoStop(int16_t servo_id, uint8_t retry_count, uint64_t timeout_ms, const int &signal); // 伺服停止
        static int ServoDisable(std::shared_ptr<hr::device::Servo> servo, uint8_t retry_count);                                         // 伺服失能
        static int ServoDisable(std::shared_ptr<hr::device::Servo> servo, uint8_t retry_count, uint64_t timeout_ms, const int &signal); // 伺服失能
        static int ServoDisable(int16_t servo_id, uint8_t retry_count);
        static int ServoDisable(int16_t servo_id, uint8_t retry_count, uint64_t timeout_ms, const int &signal); // 伺服失能

        // 同步伺服运行到位置(只可以用在 机械手的Z 和Y 轴 用在其它轴可导致卡死)
        static int SyncServoRunToPosition(const ServoPosition &servo_a, const ServoPosition &servo_b, uint8_t retry_count, uint64_t timeout_ms, const int &signal);

        // 同步等待伺服位置(只可以用在 机械手的Z 和Y 轴)
        static int SyncWaitServoPosition(const ServoPosition &servo_a, const ServoPosition &servo_b, int32_t tolerance, uint16_t retry_count, uint64_t timeout_ms, const int &signal);
    };
} // namespace hr::device