#include "hr_control_board_util.hpp"
#include "hr_device_util.hpp"
#include "hr_device.hpp"
#include <thread>
#include <algorithm>

namespace hr::device
{
    int ControlBoardUtil::ReadDI(const std::string &port_name, bool &value, uint8_t retry_count)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            auto [valid, code] = control_board->ReadDI(port_name, value);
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

    int ControlBoardUtil::ReadDI(const std::string &port_name, bool &value, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = control_board->ReadDI(port_name, value);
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
            }
            return code;
        }
        return 0;
    }

    int ControlBoardUtil::ReadDI(std::vector<bool> &values, uint8_t retry_count)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            auto [valid, code] = control_board->ReadDI(values);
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

    int ControlBoardUtil::ReadDI(std::vector<bool> &values, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = control_board->ReadDI(values);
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
            }
            return code;
        }
        return 0;
    }

    // 等待数字输入
    int ControlBoardUtil::WaitDI(const std::string &port_name, bool level, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        bool value;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = control_board->ReadDI(port_name, value);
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
            // 清除重试次数
            retry_num = 0;
            if (level == value)
            {
                break;
            }
            // 检测超时
            UTIL_CHECK_TIMEOUT(timer, timeout_ms); // 检测超时
        }
        return 0;
    }

    int ControlBoardUtil::ReadDO(const std::string &port_name, bool &value, uint8_t retry_count)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            auto [valid, code] = control_board->ReadDO(port_name, value);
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
    int ControlBoardUtil::ReadDO(const std::string &port_name, bool &value, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = control_board->ReadDO(port_name, value);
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
            }
            return code;
        }
        return 0;
    }

    int ControlBoardUtil::ReadDO(std::vector<bool> &values, uint8_t retry_count)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            auto [valid, code] = control_board->ReadDO(values);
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
    int ControlBoardUtil::ReadDO(std::vector<bool> &values, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = control_board->ReadDO(values);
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
            }
            return code;
        }
        return 0;
    }

    // 设置数字输出
    int ControlBoardUtil::SetOutput(std::string &port_name, bool level, uint8_t retry_count)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            auto [valid, code] = control_board->SetDO(port_name, level);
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

    // 设置数字输出
    int ControlBoardUtil::SetOutput(std::string &port_name, bool level, uint8_t retry_count, uint64_t timeout_ms, const int &signal)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = control_board->SetDO(port_name, level);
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
            }
            return code;
        }
        return 0;
    }

    int ControlBoardUtil::ReadInput(const std::string &register_name, int32_t &values, uint8_t retry_count, ControlBoard::ByteOrder byte_order)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            auto [valid, code] = control_board->ReadInput(register_name, values, byte_order);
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
    int ControlBoardUtil::ReadInput(const std::string &register_name, int32_t &values, uint8_t retry_count, uint64_t timeout_ms, const int &signal, ControlBoard::ByteOrder byte_order)
    {
        auto control_board = hr::device::DeviceFactory::GetControlBoard();
        int retry_num = 0;
        Timer timer;
        for (;;)
        {
            UTIL_CHECK_SIGNAL(signal);
            auto [valid, code] = control_board->ReadInput(register_name, values, byte_order);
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
            }
            return code;
        }
        return 0;
    }

    // 读取无人机校准值
    int ControlBoardUtil::ReadYDroneCalibration(int32_t &value, const int &signal)
    {
        int32_t values[15];
        int32_t v;
        // 读取15次输入
        for (int i = 0; i < 15; i++)
        {
            int code = ReadInput("DistanceSensor", v, 5, 5000, signal);
            if (code != 0)
            {
                return code;
            }
            //std::cout << __FUNCTION__ << v << std::endl;
            LINFO("FUN {} L {} : value {}", __FUNCTION__, __LINE__, v);
            values[i] = v;
        }

        std::sort(values, values + 15);
        std::cout << 15 / 2 << std::endl;
        value = values[15 / 2];

//        std::cout << "sort:value ";
//        for (int i = 0; i < 15; i++)
//        {
//            std::cout << "index:" << i << values[i] << "  ";
//        }
//        std::cout << std::endl;
        std::cout <<__FUNCTION__<< value << std::endl;
        LINFO("FUN {} L {} : end value {}", __FUNCTION__, __LINE__, value);
        return 0;
    }

    int ControlBoardUtil::ReadZDroneCalibration(int32_t &value, const int &signal)
    {
        int32_t values[15];
        int32_t v;
        // 读取15次输入
        for (int i = 0; i < 15; i++)
        {
            int code = ReadInput("DistanceSensor2", v, 5, 5000, signal);
            if (code != 0)
            {
                return code;
            }
            //std::cout << __FUNCTION__ << v << std::endl;
            LINFO("FUN {} L {} : value {}", __FUNCTION__, __LINE__, v);
            values[i] = v;
        }

        std::sort(values, values + 15);
        std::cout << 15 / 2 << std::endl;
        value = values[15 / 2];

//        std::cout << "sort:value ";
//        for (int i = 0; i < 15; i++)
//        {
//            std::cout << "index:" << i << values[i] << "  ";
//        }
//        std::cout << std::endl;
        std::cout <<__FUNCTION__<< value << std::endl;
        LINFO("FUN {} L {} : end value {}", __FUNCTION__, __LINE__, value);
        return 0;
    }

}