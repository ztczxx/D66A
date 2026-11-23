#include "hr_main_config.hpp"

namespace hr::config
{
    Main::Main(const YAML::Node &node)
    {
        _command_bind_address = node["command_bind_address"].as<std::string>();
        _command_bind_context_num = node["command_bind_context_num"].as<int>();
        _service_ip_address = node["service_ip_address"].as<std::string>();
        _service_ip_port = node["service_ip_port"].as<int>();
    }

}