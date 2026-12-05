#ifndef __HR_LOGGER_HPP__
#define __HR_LOGGER_HPP__
#include <spdlog/spdlog.h>
#include <spdlog/sinks/rotating_file_sink.h>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <hr_config.hpp>
#include <filesystem>
#include "iostream"

namespace hr::logger
{

#define CLOG_INF(...)                                                \
    {                                                                \
        hr::logger::Logger::GetLogger("std_log")->info(__VA_ARGS__); \
    }
#define CLOG_DBG(...)                                                 \
    {                                                                 \
        hr::logger::Logger::GetLogger("std_log")->debug(__VA_ARGS__); \
    }
#define CLOG_WRN(...)                                                \
    {                                                                \
        hr::logger::Logger::GetLogger("std_log")->warn(__VA_ARGS__); \
    }
#define CLOG_ERR(...)                                                 \
    {                                                                 \
        hr::logger::Logger::GetLogger("std_log")->error(__VA_ARGS__); \
    }
#define CLOG_CRIT(...)                                                   \
    {                                                                    \
        hr::logger::Logger::GetLogger("std_log")->critical(__VA_ARGS__); \
    }
#define CLOG_TRACE(...)                                               \
    {                                                                 \
        hr::logger::Logger::GetLogger("std_log")->trace(__VA_ARGS__); \
    }

#define FLOG_INF(...)                                                     \
    {                                                                     \
        hr::logger::Logger::GetLogger("std_file_log")->info(__VA_ARGS__); \
    }
#define FLOG_DBG(...)                                                      \
    {                                                                      \
        hr::logger::Logger::GetLogger("std_file_log")->debug(__VA_ARGS__); \
    }
#define FLOG_WRN(...)                                                     \
    {                                                                     \
        hr::logger::Logger::GetLogger("std_file_log")->warn(__VA_ARGS__); \
    }
#define FLOG_ERR(...)                                                      \
    {                                                                      \
        hr::logger::Logger::GetLogger("std_file_log")->error(__VA_ARGS__); \
    }
#define FLOG_CRIT(...)                                                        \
    {                                                                         \
        hr::logger::Logger::GetLogger("std_file_log")->critical(__VA_ARGS__); \
    }
#define FLOG_TRACE(...)                                                    \
    {                                                                      \
        hr::logger::Logger::GetLogger("std_file_log")->trace(__VA_ARGS__); \
    }


#define MBL_INF(...)                                                     \
{                                                                     \
    hr::logger::Logger::GetLogger("modbus_log")->info(__VA_ARGS__); \
}
#define MBL_DBG(...)                                                      \
    {                                                                      \
        hr::logger::Logger::GetLogger("modbus_log")->debug(__VA_ARGS__); \
    }
#define MBL_WRN(...)                                                     \
    {                                                                     \
        hr::logger::Logger::GetLogger("modbus_log")->warn(__VA_ARGS__); \
    }
#define MBL_ERR(...)                                                      \
    {                                                                      \
        hr::logger::Logger::GetLogger("modbus_log")->error(__VA_ARGS__); \
    }
#define MBL_CRIT(...)                                                        \
    {                                                                         \
        hr::logger::Logger::GetLogger("modbus_log")->critical(__VA_ARGS__); \
    }
#define MBL_TRACE(...)                                                    \
    {                                                                      \
        hr::logger::Logger::GetLogger("modbus_log")->trace(__VA_ARGS__); \
    }

#define RLOG_INF(...)                                                       \
    {                                                                       \
        hr::logger::Logger::GetLogger("robot_log")->info(__VA_ARGS__);     \
    }
#define RLOG_DBG(...)                                                        \
    {                                                                        \
        hr::logger::Logger::GetLogger("robot_log")->debug(__VA_ARGS__);     \
    }
#define RLOG_WRN(...)                                                       \
    {                                                                       \
        hr::logger::Logger::GetLogger("robot_log")->warn(__VA_ARGS__);     \
    }
#define RLOG_ERR(...)                                                        \
    {                                                                        \
        hr::logger::Logger::GetLogger("robot_log")->error(__VA_ARGS__);     \
    }
#define RLOG_CRIT(...)                                                          \
    {                                                                           \
        hr::logger::Logger::GetLogger("robot_log")->critical(__VA_ARGS__);     \
    }
#define RLOG_TRACE(...)                                                      \
    {                                                                        \
        hr::logger::Logger::GetLogger("robot_log")->trace(__VA_ARGS__);     \
    }

#define LINFO(...) CLOG_INF(__VA_ARGS__) FLOG_INF(__VA_ARGS__)
#define LDEBUG(...) CLOG_DBG(__VA_ARGS__) FLOG_DBG(__VA_ARGS__)
#define LWARN(...) CLOG_WRN(__VA_ARGS__) FLOG_WRN(__VA_ARGS__)
#define LERROR(...) CLOG_ERR(__VA_ARGS__) FLOG_ERR(__VA_ARGS__)
#define LCRIT(...) CLOG_CRIT(__VA_ARGS__) FLOG_CRIT(__VA_ARGS__)
#define LTRACE(...) CLOG_TRACE(__VA_ARGS__) FLOG_TRACE(__VA_ARGS__)

#define LRINFO(...) CLOG_INF(__VA_ARGS__) FLOG_INF(__VA_ARGS__) RLOG_INF(__VA_ARGS__)
#define LRDEBUG(...) CLOG_DBG(__VA_ARGS__) FLOG_DBG(__VA_ARGS__) RLOG_DBG(__VA_ARGS__)
#define LRWARN(...) CLOG_WRN(__VA_ARGS__) FLOG_WRN(__VA_ARGS__) RLOG_WRN(__VA_ARGS__)
#define LRERROR(...) CLOG_ERR(__VA_ARGS__) FLOG_ERR(__VA_ARGS__) RLOG_ERR(__VA_ARGS__)
#define LRCRIT(...) CLOG_CRIT(__VA_ARGS__) FLOG_CRIT(__VA_ARGS__) RLOG_CRIT(__VA_ARGS__)
#define LRTRACE(...) CLOG_TRACE(__VA_ARGS__) FLOG_TRACE(__VA_ARGS__) RLOG_TRACE(__VA_ARGS__)

    namespace fs = std::filesystem;

    class Logger
    {
    private:
        static std::unordered_map<std::string, std::shared_ptr<spdlog::logger>> _loggers;

    public:
        Logger() = delete;
        static void Init(const std::unordered_map<std::string, hr::config::Logger> &loggers_config);

        static std::shared_ptr<spdlog::logger> &GetLogger(const std::string &logger_name);

        static std::unordered_map<std::string, std::shared_ptr<spdlog::logger>> &GetLoggers();
    };
}

#endif // __HR_LOGGER_HPP__