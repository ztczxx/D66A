#ifndef __HR_LOGGER_CONFIG_HPP__
#define __HR_LOGGER_CONFIG_HPP__
#include <string>
#include <yaml-cpp/yaml.h>
#include <filesystem>

namespace hr::config
{

    namespace fs = std::filesystem;

    class Logger
    {
    private:
        std::string _logger_name;
        std::string _log_path;
        std::string _filename;
        std::string _level;
        std::string _pattern;
        size_t _max_file_size;
        size_t _max_files;
        bool _rotate_on_open;

    public:
        Logger() = delete;
        Logger(const YAML::Node &node);

        const std::string &LoggerName() const { return _logger_name; }
        const std::string &LogPath() const { return _log_path; }
        const std::string &Filename() const { return _filename; }
        const std::string &Level() const { return _level; }
        const std::string &Pattern() const { return _pattern; }
        size_t MaxFileSize() const { return _max_file_size; }
        size_t MaxFiles() const { return _max_files; }
        bool RotateOnOpen() const { return _rotate_on_open; }

        bool operator==(const Logger &rhs) const
        {
            if (_logger_name == rhs._logger_name)
            {
                return true;
            }

            return (fs::path(_log_path) / _filename) == (fs::path(rhs._log_path) / rhs._filename);
        }
    };
}

#endif // __HR_LOGGER_CONFIG_HPP__