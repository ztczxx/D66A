#include "hr_sm45bl_util.hpp"
#include <cstdint>
#include "hr_device.hpp"
#include "hr_device_util.hpp"

namespace hr::device
{

    int Sm45BlUtil::RunToAngle(uint8_t id, int16_t angle, uint16_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto dev = DeviceFactory::GetSm45Bl(id);
        // 设置位置点
        hr::store::StoreFactory::GetState()->AddAngleServoLastAngle(id, angle);
        int retry_num = 0;
        uint16_t delay_ms = 100;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = dev->RunToAngle(angle);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < (retry_count + 16))
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(delay_ms));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
                return code;
            }
            break;
        }
        return 0;
    }
    int Sm45BlUtil::WaitAngle(uint8_t id,
                              int16_t angle,
                              int32_t tolerance,
                              uint16_t retry_count,
                              uint64_t timeout_ms,
                              const int &signal)
    {
        auto dev = DeviceFactory::GetSm45Bl(id);
        int retry_num = 0;
        hr::device::ModbusRtuSM45BL::Status status;
        Timer timer;
        float last_angle = 0;
        // 二次角度相同次数
        int angle_same_count = 0;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = dev->GetStatus(status);
            UTIL_CHECK_SIGNAL(signal);
            if (!valid)
            {
                if (retry_num++ < retry_count + 16)
                {
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
                    continue;
                }
                return code;
            }
            // 清除重试次数
            retry_num = 0;
            if (labs(status.angle - angle) <= tolerance) // 小于允许误差说明到位了
            {
                // std::cout << "status.angle" << status.angle << std::endl;
                // std::cout << "angle" << angle << std::endl;
                break;
            }

            // if (labs(status.angle - angle) <= tolerance)
            // {
            //     if (++angle_same_count > retry_count + 3)
            //     {
            //         return hr::error::HR_SERVO_NOT_RUNNING_CODE; // 多次相同伺服没有运行
            //     }
            // }
            // else
            // {
            //     angle_same_count = 0;
            // }

            // last_angle = status.angle;

            // std::cout << "wait status.angle" << status.angle << std::endl;
            // std::cout << "wait angle" << angle << std::endl;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
        }
        return 0;
    }

}