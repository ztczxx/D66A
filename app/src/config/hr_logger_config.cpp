#include "hr_logger_config.hpp"

namespace hr::config
{
    Logger::Logger(const YAML::Node &node)
    {
        _logger_name = node["logger_name"].as<std::string>();
        _log_path = node["log_path"].as<std::string>();
        _filename = node["filename"].as<std::string>();
        _level = node["level"].as<std::string>();
        _pattern = node["pattern"].as<std::string>();
        _max_file_size = node["max_file_size"].as<size_t>();
        _max_files = node["max_files"].as<size_t>();
        _rotate_on_open = node["rotate_on_open"].as<bool>();
    }

}
