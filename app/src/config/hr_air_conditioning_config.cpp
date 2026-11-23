#include "hr_air_conditioning_config.hpp"
namespace hr::config
{
    AirConditioning::AirConditioning(const YAML::Node &node)
    {
        _id = node["id"].as<uint16_t>();
        _name = node["name"].as<std::string>();
        _port_type = node["port_type"].as<std::string>();
        _serial_name = node["serial_name"].as<std::string>();
        _slave_id = node["slave_id"].as<uint8_t>();
        _is_enable = node["is_enable"].as<bool>();
    }

}