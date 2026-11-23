#ifndef __HR_SERIAL_CONFIG_HPP__
#define __HR_SERIAL_CONFIG_HPP__

#include <cstdint>
#include <string>
#include <yaml-cpp/yaml.h>

namespace hr::config
{
    class Serial
    {
    private:
        std::string _name;
        std::string _device;
        uint32_t _baud;
        uint8_t _data_bits;
        uint8_t _stop_bits;
        char _parity;
        bool _is_modbus;
        bool _is_enable;

    public:
        Serial() = delete;
        Serial(const YAML::Node &node);

        const std::string &Name() const { return _name; }
        const std::string &Device() const { return _device; }
        const std::uint32_t Baud() const { return _baud; }
        const std::uint8_t DataBits() const { return _data_bits; }
        const uint8_t StopBits() const { return _stop_bits; }
        const char Parity() const { return _parity; }
        const bool IsModbus() const { return _is_modbus; }
        const bool IsEnable() const { return _is_enable; }

        // ==运算符重载
        bool operator==(const Serial &rhs) const
        {
            return _name == rhs._name || _device == rhs._device;
        }
    };
}

#endif // __HR_SERIAL_CONFIG_HPP__