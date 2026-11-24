#include "hr_servo_util.hpp"
#include <thread>
#include "hr_device.hpp"
#include "hr_error.hpp"
#include "hr_device_util.hpp"
#include <future>
#include "hr_logger.hpp"

namespace hr::device
{

    int ServoUtil::GetRealtimePosition(std::shared_ptr<hr::device::Servo> servo, int32_t &pos, uint8_t retry_count)
    {
        uint8_t retry_num = 0;
        for (;;)
        {
            auto [valid, code] = servo->GetRealtimePosition(pos);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
            }
            return code;
        }
        return 0;
    }

    int ServoUtil::GetRealtimeSpeed(std::shared_ptr<hr::device::Servo> servo, int16_t &speed, uint8_t retry_count)
    {
        uint8_t retry_num = 0;
        for (;;)
        {
            auto [valid, code] = servo->GetRealtimeSpeed(speed);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
            }

            return code;
        }
        return 0;
    }

    int ServoUtil::GetFaultCode(std::shared_ptr<hr::device::Servo> servo, uint16_t &fault_code, uint8_t retry_count)
    {
        uint8_t retry_num = 0;
        for (;;)
        {
            auto [valid, code] = servo->GetFaultCode(fault_code);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
            }

            return code;
        }
        return 0;
    }

    int ServoUtil::GetRealtimeTorque(std::shared_ptr<hr::device::Servo> servo, int16_t &torque, uint8_t retry_count)
    {
        uint8_t retry_num = 0;
        for (;;)
        {
            auto [valid, code] = servo->GetRealtimeTorque(torque);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
            }

            return code;
        }
        return 0;
    }

    int ServoUtil::GetDi(std::shared_ptr<hr::device::Servo> servo, uint16_t &di, uint8_t retry_count)
    {
        uint8_t retry_num = 0;
        for (;;)
        {
            auto [valid, code] = servo->GetDi(di);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
            }

            return code;
        }
        return 0;
    }

    int ServoUtil::GetRealtimePosition(int16_t servo_id, int32_t &pos, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto servo = DeviceFactory::GetServo(servo_id);
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo->GetRealtimePosition(pos);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
                return code;
            }
            break;
        }
        return 0;
    }

    int ServoUtil::GetRealtimeTorque(int16_t servo_id, int16_t &torque, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto servo = DeviceFactory::GetServo(servo_id);
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo->GetRealtimeTorque(torque);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
                return code;
            }
            break;
        }
        return 0;
    }

    // 伺服运行到点
    int ServoUtil::ServoRunToPosition(int16_t servo_id,
                                      int32_t position,
                                      uint16_t speed,
                                      uint16_t acc_time,
                                      uint16_t retry_count,
                                      uint64_t timeout_ms, const int &signal)
    {
        auto servo = DeviceFactory::GetServo(servo_id);
        // 设置位置点
        hr::store::StoreFactory::GetState()->AddServoLastPosition(servo_id, position);
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo->RunToPosition(position, speed, acc_time);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
                return code;
            }
            break;
        }
        return 0;
    }

    // 等待伺服到位位置
    int ServoUtil::WaitServoPosition(int16_t servo_id,
                                     int32_t position,
                                     int32_t tolerance,
                                     uint16_t retry_count,
                                     uint64_t timeout_ms,
                                     const int &signal)
    {
        auto servo = DeviceFactory::GetServo(servo_id);
        int retry_num = 0;
        int32_t pos, last_pos;
        Timer timer;
        // pos 相同次数
        int pos_same_count = 0;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo->GetRealtimePosition(pos);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
                LINFO("FUN<{}>L:{} id={} need_pos={} pos={} tolerance={} retry_count={} timeout_ms={}",
                    __FUNCTION__, __LINE__, servo_id, position, pos, tolerance, retry_count, timeout_ms);
                return code;
            }
            // 清除重试次数
            retry_num = 0;
            if (labs(pos - position) <= tolerance) // 小于允许误差说明到位了
            {
                break;
            }

            if (pos == last_pos)
            {
                if (++pos_same_count > retry_count + 3)
                {
                    return hr::error::HR_SERVO_NOT_RUNNING_CODE; // 多次相同伺服没有运行
                }
            }
            else
            {
                pos_same_count = 0;
            }

            last_pos = pos;

            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
        }
        return 0;
    }

    // 等待伺服到力矩
    int ServoUtil::WaitServoTorque(int16_t servo_id, int16_t torque, uint16_t tolerance, uint16_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto servo = DeviceFactory::GetServo(servo_id);
        int retry_num = 0;
        int16_t tor;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo->GetRealtimeTorque(tor);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
                LINFO("FUN<{}>L:{} id={} need_torque={} tor={} tolerance={} retry_count={} timeout_ms={}",
                    __FUNCTION__, __LINE__, servo_id, torque, tor, tolerance, retry_count, timeout_ms);
                return code;
            }

            // LERROR("wait torque:tor  {}, torque {}", tor, torque);
            // 清除重试次数
            retry_num = 0;
            if (labs(tor - (10 * torque)) <= (10 * tolerance)) // 小于允许误差说明到位了
            {
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
        }
        return 0;
    }

    // 伺服运行力矩函数
    int ServoUtil::ServoRunTorque(int16_t servo_id, int32_t torque, uint16_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto servo = DeviceFactory::GetServo(servo_id);
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo->RunTorque(torque);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
            }
            return code;
        }
        return 0;
    }

    int ServoUtil::ServoStop(std::shared_ptr<hr::device::Servo> servo, uint8_t retry_count)
    {
        uint8_t retry_num = 0;
        for (;;)
        {
            auto [valid, code] = servo->Stop();
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    continue;
                }
            }
            return code;
        }
        return 0;
    }
    int ServoUtil::ServoStop(int16_t servo_id, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto servo = DeviceFactory::GetServo(servo_id);
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo->Stop();
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
            }
            return code;
        }
    } // 伺服失能
    int ServoUtil::ServoDisable(int16_t servo_id, uint8_t retry_count)
    {
        auto servo = DeviceFactory::GetServo(servo_id);
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo->Disable();
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    continue;
                }
            }
            return code;
        }
        return 0;
    } // 伺服失能
    int ServoUtil::ServoDisable(int16_t servo_id, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto servo = DeviceFactory::GetServo(servo_id);
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo->Disable();
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
            }
            return code;
        }
    } // 伺服失能

    // 同步伺服运行到位置(只可以用在 机械手的Z 和Y 轴 用在其它轴可导致卡死)
    int ServoUtil::SyncServoRunToPosition(const ServoPosition &servo_a, const ServoPosition &servo_b, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {

        if (servo_a.servo_id == servo_b.servo_id)
        {
            LERROR("SyncServoPosition servo id error");
            exit(1);
            return -1;
        }

        Timer timer;
        auto servo_a_ptr = std::dynamic_pointer_cast<ModbusRtuServo>(DeviceFactory::GetServo(servo_a.servo_id));
        auto servo_b_ptr = std::dynamic_pointer_cast<ModbusRtuServo>(DeviceFactory::GetServo(servo_b.servo_id));

        auto servo_a_mutex = servo_a_ptr->UnSafeGetMutex();
        auto servo_b_mutex = servo_b_ptr->UnSafeGetMutex();

        std::lock_guard<std::mutex> locka(*servo_a_mutex);
        std::lock_guard<std::mutex> lockb(*servo_b_mutex);

        // 设置A 位置
        auto future_a = std::async(std::launch::async, [&]() -> int
                                   { 
        int retry_num = 0;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo_a_ptr->UnSafeSetPosition(servo_a.position, servo_a.speed, servo_a.acc_time);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
            }
            return code;
        } });

        // 设置B 位置
        auto future_b = std::async(std::launch::async, [&]() -> int
                                   { 
        int retry_num = 0;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo_b_ptr->UnSafeSetPosition(servo_b.position, servo_b.speed, servo_b.acc_time);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
            }
            return code;
        } });

        int a_code = future_a.get();
        int b_code = future_b.get();
        if (a_code != 0)
        {
            return a_code;
        }
        if (b_code != 0)
        {
            return b_code;
        }

        // 多线程执行同步运行
        future_a = std::async(std::launch::async, [&]() -> int
                              { 
        int retry_num = 0;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo_a_ptr->UnSafeRunToPosition();
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
            }
            return code;
        } });
        future_b = std::async(std::launch::async, [&]() -> int
                              { 
        int retry_num = 0;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = servo_b_ptr->UnSafeRunToPosition();
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
            }
            return code;
        } });

        a_code = future_a.get();
        b_code = future_b.get();
        return a_code == 0 ? b_code : a_code;
    } // 同步伺服位置(只可以用在 机械手的Z 和Y 轴)
    // 同步等待伺服位置(只可以用在 机械手的Z 和Y 轴)
    int ServoUtil::SyncWaitServoPosition(const ServoPosition &servo_a, const ServoPosition &servo_b, int32_t tolerance, uint16_t retry_count, uint64_t timeout_ms, const int &signal)
    {

        if (servo_a.servo_id == servo_b.servo_id)
        {
            LERROR("SyncServoPosition servo id error");
            exit(1);
            return -1;
        }

        auto future_a = std::async(std::launch::async, [&]() -> int
                                   { return WaitServoPosition(servo_a.servo_id, servo_a.position, tolerance, retry_count, timeout_ms, signal); });
        auto future_b = std::async(std::launch::async, [&]() -> int
                                   { return WaitServoPosition(servo_b.servo_id, servo_b.position, tolerance, retry_count, timeout_ms, signal); });

        int a_code = future_a.get();
        int b_code = future_b.get();
        return a_code == 0 ? b_code : a_code;
    }

}