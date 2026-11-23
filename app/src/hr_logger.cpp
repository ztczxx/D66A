#include "hr_logger.hpp"
#include <algorithm>
namespace hr::logger
{

    std::unordered_map<std::string, std::shared_ptr<spdlog::logger>> Logger::_loggers;

    void Logger::Init(const std::unordered_map<std::string, hr::config::Logger> &loggers_config)
    {
		spdlog::flush_every(std::chrono::seconds(1));
        for (auto &item : loggers_config)
        {
            auto l = item.second;
            std::shared_ptr<spdlog::logger> logger_ptr;
            if (l.LogPath() == "console")
            {
                logger_ptr = spdlog::stdout_color_mt("console");
            }
            else
            {
                logger_ptr = spdlog::rotating_logger_mt(l.LoggerName(), (fs::path(l.LogPath()) / fs::path(l.Filename())).string(), l.MaxFileSize(), l.MaxFiles(), l.RotateOnOpen());
            }

            logger_ptr->set_pattern(l.Pattern());
            logger_ptr->set_level(spdlog::level::from_str(l.Level()));
            logger_ptr->flush_on(spdlog::level::trace);
            _loggers.emplace(
                item.first,
                logger_ptr);
        }
    }

    std::shared_ptr<spdlog::logger> &Logger::GetLogger(const std::string &logger_name)
    {
        if (_loggers.find(logger_name) == _loggers.end())
        {
            throw std::runtime_error("Logger not found logger_name: " + logger_name);
        }
        return _loggers.at(logger_name);
    }

    std::unordered_map<std::string, std::shared_ptr<spdlog::logger>> &Logger::GetLoggers()
    {
        return _loggers;
    }

}