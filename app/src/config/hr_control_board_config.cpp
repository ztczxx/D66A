#include "hr_control_board_config.hpp"
#include "stdexcept"
namespace hr::config
{
    ControlBoard::ControlBoard(const YAML::Node &node)
    {
        _serial_name = node["serial_name"].as<std::string>();
        _slave_id = node["slave_id"].as<uint8_t>();
        _discrete_inputs.base_address = node["discrete_inputs"]["base_address"].as<uint32_t>();
        _discrete_inputs.port_count = node["discrete_inputs"]["port_count"].as<uint16_t>();
        const YAML::Node &discrete_port_nodes = node["discrete_inputs"]["ports"];
        for (const auto &discrete_port_node : discrete_port_nodes)
        {
            std::string name = discrete_port_node["name"].as<std::string>();
            if (_discrete_inputs.ports.find(name) != _discrete_inputs.ports.end())
            {
                // 参数错误
                throw std::invalid_argument("discrete_inputs port name repeat (" + name + ")");
            }
            DiscreteInputsPort discrete_port;
            discrete_port.name = discrete_port_node["name"].as<std::string>();
            discrete_port.index = discrete_port_node["index"].as<uint16_t>();
            discrete_port.is_enable = discrete_port_node["is_enable"].as<bool>();
            discrete_port.notes = discrete_port_node["notes"].as<std::string>();
            _discrete_inputs.ports[name] = discrete_port;
        }

        _coils.base_address = node["coils"]["base_address"].as<uint32_t>();
        _coils.port_count = node["coils"]["port_count"].as<uint16_t>();
        const YAML::Node &coils_port_nodes = node["coils"]["ports"];
        for (const auto &coils_port_node : coils_port_nodes)
        {
            std::string name = coils_port_node["name"].as<std::string>();
            if (_coils.ports.find(name) != _coils.ports.end())
            {
                // 有重复的名称
                throw std::invalid_argument("coils port name repeat (" + name + ")");
            }
            CoilsPort coils_port;
            coils_port.name = coils_port_node["name"].as<std::string>();
            coils_port.index = coils_port_node["index"].as<uint16_t>();
            coils_port.default_value = coils_port_node["default_value"].as<bool>();
            coils_port.is_enable = coils_port_node["is_enable"].as<bool>();
            coils_port.notes = coils_port_node["notes"].as<std::string>();
            _coils.ports[name] = coils_port;
        }

        _input_registers.base_address = node["input_registers"]["base_address"].as<uint32_t>();
        _input_registers.register_count = node["input_registers"]["register_count"].as<uint16_t>();
        const YAML::Node &input_register_nodes = node["input_registers"]["registers"];
        for (const auto &input_register_node : input_register_nodes)
        {
            std::string name = input_register_node["name"].as<std::string>();
            if (_input_registers.registers.find(name) != _input_registers.registers.end())
            {
                // 有重复的名称
                throw std::invalid_argument("input_registers register name repeat (" + name + ")");
            }
            InputRegister input_register;
            input_register.name = input_register_node["name"].as<std::string>();
            input_register.register_index = input_register_node["register_index"].as<uint16_t>();
            input_register.size = input_register_node["size"].as<uint8_t>();
            input_register.is_enable = input_register_node["is_enable"].as<bool>();
            input_register.notes = input_register_node["notes"].as<std::string>();
            _input_registers.registers[name] = input_register;
        }
    }
}