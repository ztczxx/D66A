#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include "hr_control_board.hpp"

namespace hr::device
{

    class ControlBoardUtil
    {
    public:
        // 读取数据输入
        static int ReadDI(const std::string &port_name, bool &value, uint8_t retry_count);
        static int ReadDI(const std::string &port_name, bool &value, uint8_t retry_count, uint64_t timeout_ms, const int &signal);
        static int ReadDI(std::vector<bool> &values, uint8_t retry_count);
        static int ReadDI(std::vector<bool> &values, uint8_t retry_count, uint64_t timeout_ms, const int &signal);
        // 等待数据输入
        static int WaitDI(const std::string &port_name, bool level, uint8_t retry_count, uint64_t timeout_ms, const int &signal);

        static int ReadDO(const std::string &port_name, bool &value, uint8_t retry_count);
        static int ReadDO(const std::string &port_name, bool &value, uint8_t retry_count, uint64_t timeout_ms, const int &signal);
        static int ReadDO(std::vector<bool> &values, uint8_t retry_count);
        static int ReadDO(std::vector<bool> &values, uint8_t retry_count, uint64_t timeout_ms, const int &signal);

        static int SetOutput(std::string &port_name, bool level, uint8_t retry_count);
        static int SetOutput(std::string &port_name, bool level, uint8_t retry_count, uint64_t timeout_ms, const int &signal);
        // 读输入寄存器 (现在只有测距传感器在使用 参考hr_control_board_monitor_thread.cpp)
        //   ControlBoard::ByteOrder byte_order = ControlBoard::ByteOrder::LittleEndian  这个是字节序 有默认值 不需要传入
        static int ReadInput(const std::string &register_name, int32_t &values, uint8_t retry_count, ControlBoard::ByteOrder byte_order = ControlBoard::ByteOrder::LittleEndian);
        static int ReadInput(const std::string &register_name, int32_t &values, uint8_t retry_count, uint64_t timeout_ms, const int &signal, ControlBoard::ByteOrder byte_order = ControlBoard::ByteOrder::LittleEndian);
        // 无人机位置校准
        static int ReadYDroneCalibration(int32_t &value, const int &signal);
        static int ReadZDroneCalibration(int32_t &value, const int &signal);

    };

}