#ifndef __HR_CONFIG_HPP__
#define __HR_CONFIG_HPP__

#include <string>
#include <cstdint>
#include <unordered_map>
#include <yaml-cpp/yaml.h>
#include <filesystem>

#include "hr_serial_config.hpp"
#include "hr_servo_config.hpp"
#include "hr_battery_group_config.hpp"
#include "hr_control_board_config.hpp"
#include "hr_logger_config.hpp"
#include "hr_air_conditioning_config.hpp"
#include "hr_main_config.hpp"
#include "hr_cache_config.hpp"
#include "hr_command_config.hpp"
#include "hr_servo_config_config.hpp"
// #include "hr_clamping_jaw_config.hpp"
#include "hr_wind_speed_direction_config.hpp"
#include "hr_temperature_humidity_config.hpp"
#include "hr_sm45bl_config.hpp"
#include "hr_robot_proxy_config.hpp"

namespace hr::config
{

    namespace fs = std::filesystem;

    class ConfigFactory
    {
    private:
        static std::unordered_map<std::string, Logger> _loggers;                    ///< 日志配置
        static std::unordered_map<std::string, Serial> _serials;                    ///< 串口配置
        static std::unordered_map<uint16_t, Servo> _servos;                         ///< 伺服配置
        static std::shared_ptr<ControlBoard> _control_board_ptr;                    ///< 控制板配置
        static std::unordered_map<int, BatteryGroup> _battery_groups;               ///< 电池组配置
        static std::unordered_map<std::string, AirConditioning> _air_conditionings; ///< 空调配置
        static std::shared_ptr<Cache> _cache;                                       ///< 缓存配置
        static std::shared_ptr<Main> _main;                                         ///< 主配置
        static std::shared_ptr<ServoConfig> servo_config_ptr_;                      ///< 伺服配置
        static std::shared_ptr<Command> command_ptr_;

        static std::unordered_map<std::string, TemperatureHumidity> temperature_humiditys_; ///< 温湿度传感器
        static std::unordered_map<std::string, WindSpeedDirection> wind_speed_directions_;  ///< 风速风向传感器

        static std::unordered_map<uint16_t, Sm45Bl> sm45bls_; // 舵机
        static std::shared_ptr<RobotProxy> robot_proxy_ptr_;  ///< 机械臂 ZMQ 代理配置

        static std::pair<bool, std::string> _LoadCommand(const fs::path &&path);
        static std::pair<bool, std::string> _LoadCommands(const std::vector<fs::path> &paths);
        static std::pair<bool, std::string> _LoadMain(const fs::path &&path);
        static std::pair<bool, std::string> _LoadLogger(const fs::path &&path);
        static std::pair<bool, std::string> _LoadSerial(const fs::path &&path);
        static std::pair<bool, std::string> _LoadServo(const fs::path &&path);
        static std::pair<bool, std::string> _LoadBatteryGroup(const fs::path &&path);
        static std::pair<bool, std::string> _LoadControlBoard(const fs::path &&path);
        static std::pair<bool, std::string> _LoadAirConditioning(const fs::path &&path);
        static std::pair<bool, std::string> _LoadServoConfig(const fs::path &&path);
        static std::pair<bool, std::string> _LoadCache(const fs::path &&path);
        static std::pair<bool, std::string> _LoadWindSpeedDirection(const fs::path &&path);
        static std::pair<bool, std::string> _LoadTemperatureHumidity(const fs::path &&path);
        static std::pair<bool, std::string> _LoadSm45Bl(const fs::path &&path);
        static std::pair<bool, std::string> _LoadRobotProxy(const fs::path &&path);

    public:
        static std::pair<bool, std::string> Init(const fs::path &&path);
        static std::pair<bool, std::string> Init(const fs::path &path)
        {
            return Init(path);
        }

        static const std::unordered_map<std::string, Logger> &GetLoggers()
        {
            return _loggers;
        }

        static const std::unordered_map<std::string, Serial> &GetSerials()
        {
            return _serials;
        }

        static const std::unordered_map<uint16_t, Servo> &GetServos()
        {
            return _servos;
        }

        static const std::unordered_map<int, BatteryGroup> &GetBatteryGroups()
        {
            return _battery_groups;
        }

        static const std::shared_ptr<ControlBoard> GetControlBoard()
        {
            return _control_board_ptr;
        }

        static const std::shared_ptr<Main> GetMain()
        {
            return _main;
        }

        static const std::unordered_map<std::string, AirConditioning> &GetAirConditionings()
        {
            return _air_conditionings;
        }

        static const std::shared_ptr<Cache> GetCache()
        {
            return _cache;
        }

        static const std::shared_ptr<Command> GetCommand()
        {
            return command_ptr_;
        }

        static const std::shared_ptr<ServoConfig> GetServoConfig()
        {
            return servo_config_ptr_;
        }

        static const std::unordered_map<std::string, TemperatureHumidity> &GetTemperatureHumiditys()
        {
            return temperature_humiditys_;
        }

        static const std::unordered_map<std::string, WindSpeedDirection> &GetWindSpeedDirections()
        {
            return wind_speed_directions_;
        }

        static const std::unordered_map<uint16_t, Sm45Bl> &GetSm45Bls()
        {
            return sm45bls_;
        }

        static const std::shared_ptr<RobotProxy> GetRobotProxy()
        {
            return robot_proxy_ptr_;
        }
    };

}

#endif // __HR_CONFIG_HPP__