#ifndef __HR_CONTROL_BOARD_CONFIG_HPP__
#define __HR_CONTROL_BOARD_CONFIG_HPP__

#include <cstdint>
#include <string>
#include <unordered_map>
#include <yaml-cpp/yaml.h>

namespace hr::config
{
    // 控制板配置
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

    private:
        std::string _serial_name;
        uint8_t _slave_id;
        DiscreteInputs _discrete_inputs;
        Coils _coils;
        InputRegisters _input_registers;

    public:
        ControlBoard(const YAML::Node &node);
        const std::string &SerialName() const
        {
            return _serial_name;
        }
        uint8_t SlaveId() const
        {
            return _slave_id;
        }

        const DiscreteInputs &DiscreteInputs() const
        {
            return _discrete_inputs;
        }

        const Coils &Coils() const
        {
            return _coils;
        }

        const InputRegisters &InputRegisters() const
        {
            return _input_registers;
        }
    };
}

#endif // __HR_CONTROL_BOARD_CONFIG_HPP__