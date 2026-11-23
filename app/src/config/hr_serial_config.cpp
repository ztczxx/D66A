#include "hr_serial_config.hpp"

namespace hr::config
{
    // 串口构造
    Serial::Serial(const YAML::Node &node)
    {
        _name = node["name"].as<std::string>();
        _device = node["device"].as<std::string>();
        _baud = node["baud"].as<uint32_t>();
        _data_bits = node["data_bits"].as<uint8_t>();
        _stop_bits = node["stop_bits"].as<uint8_t>();
        _parity = node["parity"].as<char>();
        _is_modbus = node["is_modbus"].as<bool>();
        _is_enable = node["is_enable"].as<bool>();
    }
}