#include "hr_servo_config.hpp"

namespace hr::config
{
    // 伺服构造
    Servo::Servo(const YAML::Node &node)
    {
        _id = node["id"].as<uint16_t>();
        _name = node["name"].as<std::string>();
        _port_type = node["port_type"].as<std::string>();
        _port_name = node["port_name"].as<std::string>();
        _slave_id = node["slave_id"].as<uint8_t>();
        _is_enable = node["is_enable"].as<bool>();
    }
}