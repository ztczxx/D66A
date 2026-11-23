#ifndef __HR_CONTROL_BOARD_HPP__
#define __HR_CONTROL_BOARD_HPP__
#include <memory>
#include <string>
#include "hr_modbus_rtu.hpp"
#include "unordered_map"
#include <vector>

namespace hr::device
{

    class ControlBoard
    {
    public:
        struct DiscreteInputsPort
        {
            std::string name;
            uint16_t index;
            bool is_enable;
            std::string notes;
        };
        struct DiscreteInputs
        {
            uint32_t base_address;                                     ///< 基本地址
            uint16_t port_count;                                       ///< 端口数
            std::unordered_map<std::string, DiscreteInputsPort> ports; /// 端口
        };
        struct CoilsPort
        {
            std::string name;
            uint16_t index;
            bool default_value;
            bool is_enable;
            std::string notes;
        };
        struct Coils
        {
            uint32_t base_address;                            ///< 基本地址
            uint16_t port_count;                              ///< 端口数
            std::unordered_map<std::string, CoilsPort> ports; /// 端口
        };
        struct InputRegister
        {
            std::string name;
            uint16_t register_index;
            uint8_t size;
            bool is_enable;
            std::string notes;
        };
        struct InputRegisters
        {
            uint32_t base_address;                                    ///< 基本地址
            uint16_t register_count;                                  ///< 寄存器数
            std::unordered_map<std::string, InputRegister> registers; /// 寄存器
        };

        struct Config
        {
            std::string serial_name;
            uint8_t slave_id;
            DiscreteInputs discrete_inputs;
            Coils coils;
            InputRegisters input_registers;
        };

        enum class ByteOrder
        {
            BigEndian,
            LittleEndian
        };

    private:
        std::shared_ptr<Config> _config_ptr;
        std::shared_ptr<ModbusRtu> _modbus_rtu_ptr;
        std::pair<bool, int> _SetSlaveAddress()
        {
            return _modbus_rtu_ptr->SetSlaveAddress(_config_ptr->slave_id);
        }

    public:
        ControlBoard() = delete;
        ControlBoard(Config &config, std::shared_ptr<ModbusRtu> modbus_rtu) : _config_ptr(std::make_shared<Config>(config)), _modbus_rtu_ptr(modbus_rtu) {}
        ~ControlBoard() {}

        const std::shared_ptr<Config> GetConfig() const { return _config_ptr; }

        std::pair<bool, int> SetDO(const std::string &&port_name, bool value);
        std::pair<bool, int> SetDO(const std::string &port_name, bool value);
        std::pair<bool, int> SetDO(uint16_t index, bool value);
        std::pair<bool, int> ReadDO(const std::string &&port_name, bool &value);
        std::pair<bool, int> ReadDO(const std::string &port_name, bool &value);
        std::pair<bool, int> ReadDO(std::vector<bool> &values);

        std::pair<bool, int> ReadDI(const std::string &&port_name, bool &value);
        std::pair<bool, int> ReadDI(const std::string &port_name, bool &value);
        std::pair<bool, int> ReadDI(std::vector<bool> &values);
        std::pair<bool, int> ReadInput(const std::string &&register_name, uint16_t &value);
        std::pair<bool, int> ReadInput(const std::string &register_name, uint16_t &value);
        std::pair<bool, int> ReadInput(const std::string &&register_name, std::vector<uint16_t> &value);
        std::pair<bool, int> ReadInput(const std::string &register_name, std::vector<uint16_t> &value);
        std::pair<bool, int> ReadInput(std::vector<uint16_t> &values);
        std::pair<bool, int> ReadInput(const std::string &register_name, int32_t &values, ByteOrder byte_order = ByteOrder::LittleEndian);
    };

}

#endif // __HR_CONTROL_BOARD_HPP__