#ifndef __HR_MODBUS_RTU_HPP__
#define __HR_MODBUS_RTU_HPP__

#include <cstdint>
#include <modbus.h>
#include <mutex>
#include <memory>
#include <string>
#include <vector>

namespace hr::device
{
    class ModbusRtu
    {
    public:
        struct Timeout
        {
            uint32_t byte_timeout;
            uint32_t indication_timeout;
            uint32_t response_timeout;
        };
        struct Config
        {
            std::string name;
            std::string device;
            uint32_t baud;
            uint8_t data_bits;
            uint8_t stop_bits;
            char parity;
            bool is_enable;
        };

    private:
        std::shared_ptr<Config> _config_ptr;
        modbus_t *_ctx = nullptr;
        std::shared_ptr<std::mutex> _mutex_ptr;

        std::pair<bool, int> _AutoReadTimeout(int reg_count);

        std::pair<bool, int> _AutoWriteTimeout(int reg_count);

    public:
        ModbusRtu(const ModbusRtu &) = delete;
        ModbusRtu &operator=(const ModbusRtu &) = delete;
        ModbusRtu(const ModbusRtu &&) = delete;

        ModbusRtu(const Config &config);
        ~ModbusRtu();

        const std::shared_ptr<Config> GetConfig() const { return _config_ptr; }
        std::shared_ptr<std::mutex> GetMutex() { return _mutex_ptr; }

        // 前边是否成功 后边是错误码
        std::pair<bool, int> SetTimeouts(Timeout &timeout);
        // 设置从机地址
        std::pair<bool, int> SetSlaveAddress(int slave_id);

        std::pair<bool, int> Connect();
        std::pair<bool, int> SetDebug(bool enable);
        void Close();

        // 读输入寄存器
        std::pair<bool, int> ReadInputRegisters(uint16_t addr, uint16_t num_registers, uint16_t *values, Timeout timeout = Timeout{20, 50, 300});
        // 写单个寄存器
        std::pair<bool, int> WriteSingleRegister(uint16_t addr, uint16_t value, Timeout timeout = Timeout{20, 50, 300});
        // 写多个寄存器
        std::pair<bool, int> WriteMultipleRegisters(uint16_t addr, const uint16_t *values, uint16_t num_registers, Timeout timeout = Timeout{20, 50, 300});
        // 读单个寄存器
        std::pair<bool, int> ReadSingleRegister(uint16_t addr, uint16_t &value, Timeout timeout = Timeout{20, 50, 300});
        // 读多个寄存器
        std::pair<bool, int> ReadMultipleRegisters(uint16_t addr, uint16_t num_registers, uint16_t *values, Timeout timeout = Timeout{20, 50, 300});
        // 写单个线圈
        std::pair<bool, int> WriteSingleCoil(uint16_t addr, bool value, Timeout timeout = Timeout{20, 50, 300});
        // 写多个线圈
        std::pair<bool, int> WriteMultipleCoils(uint16_t addr, const bool *values, uint16_t num_coils, Timeout timeout = Timeout{20, 50, 300});
        // 读单个线圈
        std::pair<bool, int> ReadSingleCoil(uint16_t addr, bool &value, Timeout timeout = Timeout{20, 50, 300});
        // 读多个线圈
        std::pair<bool, int> ReadMultipleCoils(uint16_t addr, uint16_t num_coils, bool *values, Timeout timeout = Timeout{20, 50, 300});
        // 读单个离散输入
        std::pair<bool, int> ReadSingleDiscreteInput(uint16_t addr, bool &value, Timeout timeout = Timeout{20, 50, 300});
        // 读多个离散输入
        std::pair<bool, int> ReadMultipleDiscreteInputs(uint16_t addr, uint16_t num_inputs, bool *values, Timeout timeout = Timeout{20, 50, 300});
    };

}

#endif // __HR_MODBUS_RTU_HPP__