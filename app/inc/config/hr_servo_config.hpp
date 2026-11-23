#ifndef __HR_SERVO_CONFIG_HPP__
#define __HR_SERVO_CONFIG_HPP__

#include <yaml-cpp/yaml.h>
#include <cstdint>
#include <string>

namespace hr::config
{
    class Servo
    {
    private:
        uint16_t _id;
        std::string _name;
        std::string _port_type;
        std::string _port_name;
        uint8_t _slave_id;
        bool _is_enable;

    public:
        Servo() = delete;
        Servo(const YAML::Node &node);

        const uint16_t Id() const { return _id; }
        const std::string &Name() const { return _name; }
        const std::string &PortType() const { return _port_type; }
        const std::string &PortName() const { return _port_name; }
        const uint8_t SlaveId() const { return _slave_id; }
        const bool IsEnable() const { return _is_enable; }

        bool operator==(const Servo &rhs) const
        {
            return _id == rhs._id || _name == rhs._name || (_port_name == rhs._port_name && _slave_id == rhs._slave_id);
        }
    };
}

#endif // __HR_SERVO_CONFIG_HPP__