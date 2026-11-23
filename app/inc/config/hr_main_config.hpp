#ifndef __HR_MAIN_CONFIG_H__
#define __HR_MAIN_CONFIG_H__

#include <string>
#include <yaml-cpp/yaml.h>

namespace hr::config
{
    class Main
    {
    private:
        int _command_bind_context_num;
        std::string _command_bind_address;
        std::string _service_ip_address;
        int _service_ip_port;

    public:
        Main() = delete;
        Main(const YAML::Node &node);

        int CommandBindContextNum()
        {
            return _command_bind_context_num;
        }

        std::string &CommandBindAddress()
        {
            return _command_bind_address;
        }

        std::string &ServiceIpAddress()
        {
            return _service_ip_address;
        }

        int ServiceIpPort()
        {
            return _service_ip_port;
        }
    };
}
#endif // __HR_MAIN_CONFIG_H__