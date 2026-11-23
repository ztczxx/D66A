#include "hr_temperature_humidity_config.hpp"

namespace hr::config
{
    TemperatureHumidity::TemperatureHumidity(const YAML::Node &node)
    {
        _id = node["id"].as<uint16_t>();
        _name = node["name"].as<std::string>();
        _port_name = node["port_name"].as<std::string>();
        _slave_id = node["slave_id"].as<uint8_t>();
    }
}