#pragma once
#include <string>
#include <yaml-cpp/yaml.h>
#include <filesystem>

namespace hr::config
{

    namespace fs = std::filesystem;

    class AirConditioning
    {
    private:
        uint16_t _id;
        std::string _name;
        std::string _port_type;
        std::string _serial_name;
        uint8_t _slave_id;
        bool _is_enable;

    public:
        AirConditioning() = delete;
        AirConditioning(const YAML::Node &node);

        uint16_t Id() const
        {
            return _id;
        }

        const std::string &Name() const
        {
            return _name;
        }

        const std::string &PortType() const
        {
            return _port_type;
        }

        const std::string &SerialName() const
        {
            return _serial_name;
        }

        uint8_t SlaveId() const
        {
            return _slave_id;
        }

        bool IsEnable() const
        {
            return _is_enable;
        }

        bool operator==(const AirConditioning&rhs) const
        {
            return _id == rhs._id || _name == rhs._name || (_serial_name == rhs._serial_name && _slave_id == rhs._slave_id);
        }
    };
}