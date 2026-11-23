#ifndef __HR_BATTERY_GROUP_CONFIG_HPP__
#define __HR_BATTERY_GROUP_CONFIG_HPP__

#include <string>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include <yaml-cpp/yaml.h>
#include <algorithm>

namespace hr::config
{

    class Battery
    {
    private:
        uint16_t _id;
        std::string _name;
        bool _is_enable;
        std::vector<std::string> _owners; // left right
    public:
        Battery() = delete;
        Battery(const YAML::Node &node);

        uint16_t Id() const { return _id; }
        const std::string &Name() const { return _name; }
        bool IsEnable() const { return _is_enable; }
        const std::vector<std::string> &Owners() const { return _owners; }
        // bool IsOwnerLeft() const
        // {
        //     if (_owners.empty())
        //     {
        //         return false;
        //     }
        //     return std::find(_owners.begin(), _owners.end(), "left") != _owners.end();
        // }
        // bool IsOwnerRight() const
        // {
        //     if (_owners.empty())
        //     {
        //         return false;
        //     }
        //     return std::find(_owners.begin(), _owners.end(), "right") != _owners.end();
        // }
    };
    class BatteryGroup
    {
    private:
        uint16_t _id;
        std::string _name;
        std::string _serial_name;
        uint8_t _slave_id;
        uint16_t _register_address;
        bool _is_enable;
        std::vector<Battery> _batteries;

    public:
        BatteryGroup() = delete;
        BatteryGroup(const YAML::Node &node);

        uint16_t Id() const { return _id; }
        const std::string &Name() const { return _name; }
        const std::string &SerialName() const { return _serial_name; }
        uint8_t SlaveId() const { return _slave_id; }
        uint16_t RegisterAddress() const { return _register_address; }
        bool IsEnable() const { return _is_enable; }
        const std::vector<Battery> &Batteries() const { return _batteries; }

        bool operator==(const BatteryGroup &rhs) const
        {
            return (_id == rhs._id) || (_name == rhs._name) || (_serial_name == rhs._serial_name && _slave_id == rhs._slave_id);
        }
    };
}

#endif // __HR_BATTERY_CONFIG_HPP__