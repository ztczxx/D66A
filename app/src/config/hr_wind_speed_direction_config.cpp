#include "hr_wind_speed_direction_config.hpp"
namespace hr::config
{
    WindSpeedDirection::WindSpeedDirection(const YAML::Node &node)
    {
        _id = node["id"].as<uint16_t>();
        _name = node["name"].as<std::string>();
        _port_name = node["port_name"].as<std::string>();
        _slave_id = node["slave_id"].as<uint8_t>();
    }
}