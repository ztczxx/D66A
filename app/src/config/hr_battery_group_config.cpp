#include "hr_battery_group_config.hpp"

namespace hr::config
{
    Battery::Battery(const YAML::Node &node)
    {
        _id = node["id"].as<uint16_t>();
        _name = node["name"].as<std::string>();
        _is_enable = node["is_enable"].as<bool>();
        for (auto n : node["owners"])
        {
            _owners.push_back(n.as<std::string>());
        }
    }

    BatteryGroup::BatteryGroup(const YAML::Node &node)
    {

        _id = node["id"].as<uint16_t>();
        _name = node["name"].as<std::string>();
        _serial_name = node["serial_name"].as<std::string>();
        _slave_id = node["slave_id"].as<uint8_t>();
        _register_address = node["register_address"].as<uint16_t>();
        _is_enable = node["is_enable"].as<bool>();
        for (auto n : node["batteries"])
        {
            _batteries.emplace_back(n);
        }





    }

}