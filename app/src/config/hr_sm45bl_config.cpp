#include "hr_sm45bl_config.hpp"

namespace hr::config
{
    // 舵机构造
    Sm45Bl::Sm45Bl(const YAML::Node &node)
    {
        _id = node["id"].as<uint16_t>();
        _name = node["name"].as<std::string>();
        _port_type = node["port_type"].as<std::string>();
        _port_name = node["port_name"].as<std::string>();
        _slave_id = node["slave_id"].as<uint8_t>();
        _is_enable = node["is_enable"].as<bool>();
    }
}