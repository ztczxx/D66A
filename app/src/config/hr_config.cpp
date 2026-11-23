#include "hr_config.hpp"
#include <algorithm>
#include <vector>

namespace hr::config
{

    std::unordered_map<std::string, Logger> ConfigFactory::_loggers;
    std::unordered_map<std::string, Serial> ConfigFactory::_serials;
    std::unordered_map<uint16_t, Servo> ConfigFactory::_servos;
    std::shared_ptr<ControlBoard> ConfigFactory::_control_board_ptr;
    std::unordered_map<int, BatteryGroup> ConfigFactory::_battery_groups;
    std::unordered_map<std::string, AirConditioning> ConfigFactory::_air_conditionings;
    std::shared_ptr<Cache> ConfigFactory::_cache;
    std::shared_ptr<Main> ConfigFactory::_main;
    std::shared_ptr<Command> ConfigFactory::command_ptr_;
    std::shared_ptr<ServoConfig> ConfigFactory::servo_config_ptr_;

    std::unordered_map<std::string, TemperatureHumidity> ConfigFactory::temperature_humiditys_;
    std::unordered_map<std::string, WindSpeedDirection> ConfigFactory::wind_speed_directions_;

    std::unordered_map<uint16_t, Sm45Bl> ConfigFactory::sm45bls_; // 舵机
    std::shared_ptr<RobotProxy> ConfigFactory::robot_proxy_ptr_;

    // 初始化
    std::pair<bool, std::string> ConfigFactory::Init(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;

        // 载入主配置文件
        result = _LoadMain(path / "main.yaml");
        if (!result.first)
        {
            result.second += "(main.yaml)";
            return result;
        }
        // 载入日志配置文件
        result = _LoadLogger(path / "logger.yaml");
        if (!result.first)
        {
            result.second += "(logger.yaml)";
            return result;
        }
        // 载入串口配置文件
        result = _LoadSerial(path / "serial.yaml");
        if (!result.first)
        {
            result.second += "(serial.yaml)";
            return result;
        }
        // 载入子配置文件
        result = _LoadServo(path / "servo.yaml");
        if (!result.first)
        {
            result.second += "(servo.yaml)";
            return result;
        }
        // 载入电池组配置文件
        result = _LoadBatteryGroup(path / "battery_group.yaml");
        if (!result.first)
        {
            result.second += "(battery_group.yaml)";
            return result;
        }

        // 载入控制板配置文件
        result = _LoadControlBoard(path / "control_board.yaml");
        if (!result.first)
        {
            result.second += "(control_board.yaml)";
            return result;
        }

        // 载入空调配置文件
        result = _LoadAirConditioning(path / "air_conditioning.yaml");
        if (!result.first)
        {
            result.second += "(air_conditioning.yaml)";
            return result;
        }

        // 载入缓存配置文件
        result = _LoadCache(path / "cache.yaml");
        if (!result.first)
        {
            result.second += "(cache.yaml)";
            return result;
        }

        // 载入命令配置文件
        // result = _LoadCommand(path / "command.yaml");

        fs::path command_path = path / "command";

        std::vector<fs::path> command_paths = {command_path / "command.yaml", command_path / "step_command.yaml", command_path / "battery_command.yaml", command_path / "safety_step_command.yaml", command_path / "reset_command.yaml", command_path / "robot_command.yaml"};
        result = _LoadCommands(command_paths);

        if (!result.first)
        {
            result.second += "(command.yaml | xx_command.yaml)";
            return result;
        }

        // 载入风速风向配置文件
        result = _LoadWindSpeedDirection(path / "wind_speed_direction.yaml");
        if (!result.first)
        {
            result.second += "(wind_speed_direction.yaml)";
            return result;
        }
        // 载入温度湿度配置文件
        result = _LoadTemperatureHumidity(path / "temperature_humidity.yaml");
        if (!result.first)
        {
            result.second += "(temperature_humidity.yaml)";
            return result;
        }

        // 载入SM45BL配置文件
        result = _LoadSm45Bl(path / "sm45bl.yaml");
        if (!result.first)
        {
            result.second += "(sm45bl.yaml)";
            return result;
        }

        // 载入伺服设置配置文件
        result = _LoadServoConfig(path / "servo_config.yaml");
        if (!result.first)
        {
            result.second += "(servo_config.yaml)";
            return result;
        }

        // 载入机械臂 ZMQ 代理配置
        result = _LoadRobotProxy(path / "robot_proxy.yaml");
        if (!result.first)
        {
            result.second += "(robot_proxy.yaml)";
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入命令配置文件
    std::pair<bool, std::string> ConfigFactory::_LoadCommand(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            node = YAML::LoadFile(path);
            command_ptr_ = std::make_shared<Command>(node);
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    std::pair<bool, std::string> ConfigFactory::_LoadCommands(const std::vector<fs::path> &paths)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            if (paths.size() < 1)
            {

                result.first = false;
                result.second = "command file not find ";
                return result;
            }

            node = YAML::LoadFile(paths[0]);
            command_ptr_ = std::make_shared<Command>(node);

            for (int i = 1; i < paths.size(); i++)
            {
                node = YAML::LoadFile(paths[i]);
                command_ptr_->AppendCommand(node);
            }
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {

            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入主配置文件
    std::pair<bool, std::string> ConfigFactory::_LoadMain(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            node = YAML::LoadFile(path);
            _main = std::make_shared<Main>(node);
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入日志配置文件
    std::pair<bool, std::string> ConfigFactory::_LoadLogger(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            for (const auto &n : node)
            {
                // 创建日志
                Logger log(n);
                // 比较函数
                auto compare = [&log](const std::pair<std::string, Logger> &item)
                {
                    return item.second == log;
                };
                // 检测是否有重复项
                auto it = std::find_if(_loggers.begin(), _loggers.end(), compare);
                if (it != _loggers.end())
                {
                    result.second = "logger.yaml Logger name or file is already existing : (" + log.LoggerName() + ", " + (fs::path(log.LogPath()) / log.Filename()).string() + ")";
                    result.first = false;
                    return result;
                }
                _loggers.emplace(log.LoggerName(), log);
            }
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入串口配置文件
    std::pair<bool, std::string> ConfigFactory::_LoadSerial(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            for (const auto &n : node)
            {
                // 创建串口
                Serial s(n);
                // 比较函数
                auto compare = [&s](const std::pair<const std::string, Serial> &item)
                {
                    return item.second == s;
                };
                // 检测是否有重复项
                auto it = std::find_if(_serials.begin(), _serials.end(), compare);
                if (it != _serials.end())
                {
                    result.second = "serial.yaml Serial name or device is repeated : (" + s.Name() + ", " + s.Device() + ")";
                    result.first = false;
                    return result;
                }
                _serials.emplace(s.Name(), s);
            }
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入伺服配置文件
    std::pair<bool, std::string> ConfigFactory::_LoadServo(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            for (const auto &n : node)
            {
                // 创建伺服
                Servo s(n);
                // 比较函数
                auto compare = [&s](const std::pair<const int, Servo> &item)
                {
                    return item.second == s;
                };
                // 检测是否有重复项
                auto it = std::find_if(_servos.begin(), _servos.end(), compare);
                if (it != _servos.end())
                {
                    result.second = "servo.yaml Servo id or name or port name/slave id is repeated : (" + std::to_string(s.Id()) + ", " + s.Name() + ", " + s.PortName() + ", " + std::to_string(s.SlaveId()) + ")";
                    result.first = false;
                    return result;
                }
                // 检测串口是否存在
                auto it2 = _serials.find(s.PortName());
                if (it2 == _serials.end())
                {
                    result.second = "servo.yaml Port name is not exist : " + s.PortName();
                    result.first = false;
                    return result;
                }

                // 判断是否是modbus
                if (!it2->second.IsModbus())
                {
                    result.second = "servo.yaml Port name is not modbus : " + s.PortName();
                    result.first = false;
                    return result;
                }

                _servos.emplace(s.Id(), s);
            }
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入舵机配置文件
    std::pair<bool, std::string> ConfigFactory::_LoadSm45Bl(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            for (const auto &n : node)
            {
                // 创建sm45bl
                Sm45Bl s(n);

                // 比较函数
                auto compare = [&s](const std::pair<const uint16_t, Sm45Bl> &item)
                {
                    return item.second == s;
                };
                // 检测是否有重复项
                auto it = std::find_if(sm45bls_.begin(), sm45bls_.end(), compare);
                if (it != sm45bls_.end())
                {
                    result.second = "sm45bl.yaml sm45bl id or name or port name/slave id is repeated : (" + std::to_string(s.Id()) + ", " + s.Name() + ", " + s.PortName() + ", " + std::to_string(s.SlaveId()) + ")";
                    result.first = false;
                    return result;
                }
                // 检测串口是否存在
                auto it2 = _serials.find(s.PortName());
                if (it2 == _serials.end())
                {
                    result.second = "sm45bl.yaml Port name is not exist : " + s.PortName();
                    result.first = false;
                    return result;
                }

                // 判断是否是modbus
                if (!it2->second.IsModbus())
                {
                    result.second = "sm45bl.yaml Port name is not modbus : " + s.PortName();
                    result.first = false;
                    return result;
                }

                sm45bls_.emplace(s.Id(), s);
            }
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入机械臂 ZMQ 代理配置
    std::pair<bool, std::string> ConfigFactory::_LoadRobotProxy(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            node = YAML::LoadFile(path);
            robot_proxy_ptr_ = std::make_shared<RobotProxy>(node);
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入电池组配置文件
    std::pair<bool, std::string> ConfigFactory::_LoadBatteryGroup(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            for (const auto &n : node)
            {
                // 创建伺服
                BatteryGroup s(n);
                // 比较函数
                auto compare = [&s](const std::pair<const int, BatteryGroup> &item)
                {
                    return item.second == s;
                };
                // 检测是否有重复项
                auto it = std::find_if(_battery_groups.begin(), _battery_groups.end(), compare);
                if (it != _battery_groups.end())
                {
                    result.second = "battery_group.yaml Battery group id or name or serial name/slave id is repeated : (" + std::to_string(s.Id()) + ", " + s.Name() + ", " + s.SerialName() + ", " + std::to_string(s.SlaveId()) + ")";
                    result.first = false;
                    return result;
                }
                // 检测串口是否存在
                auto it2 = _serials.find(s.SerialName());
                if (it2 == _serials.end())
                {
                    result.second = "battery_group.yaml Serial name is not exist : " + s.SerialName();
                    result.first = false;
                    return result;
                }
                // 判断是否是modbus
                if (!it2->second.IsModbus())
                {
                    result.second = "battery_group.yaml Serial name is not modbus : " + s.SerialName();
                    return result;
                }

                _battery_groups.emplace(s.Id(), s);
            }
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入控制板配置文件
    std::pair<bool, std::string> ConfigFactory::_LoadControlBoard(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            _control_board_ptr = std::make_shared<ControlBoard>(node);
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 载入空调配置文件
    std::pair<bool, std::string> ConfigFactory::_LoadAirConditioning(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            for (const auto &n : node)
            {
                // 创建空调
                AirConditioning a(n);
                // 比较函数
                auto compare = [&a](const std::pair<const std::string, AirConditioning> &item)
                {
                    return item.second == a;
                };
                // 检测是否有重复项
                auto it = std::find_if(_air_conditionings.begin(), _air_conditionings.end(), compare);
                if (it != _air_conditionings.end())
                {
                    result.second = "air_conditioning.yaml AirConditioning id or name or serial name/slave id is repeated : (" + std::to_string(a.Id()) + ", " + a.Name() + ", " + a.SerialName() + ", " + std::to_string(a.SlaveId()) + ")";
                    result.first = false;
                    return result;
                }
                // 检测串口是否存在
                auto it2 = _serials.find(a.SerialName());
                if (it2 == _serials.end())
                {
                    result.second = "air_conditioning.yaml Serial name is not exist : " + a.SerialName();
                    result.first = false;
                    return result;
                }
                // 判断是否是modbus
                if (!it2->second.IsModbus())
                {
                    result.second = "air_conditioning.yaml Serial name is not modbus : " + a.SerialName();
                    return result;
                }

                _air_conditionings.emplace(a.Name(), a);
            }
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    std::pair<bool, std::string> ConfigFactory::_LoadServoConfig(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            servo_config_ptr_ = std::make_shared<ServoConfig>(node);
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        result.first = true;
        return result;
    }

    std::pair<bool, std::string> ConfigFactory::_LoadCache(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            _cache = std::make_shared<Cache>(node);
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        result.first = true;
        return result;
    }

    // 风速风向
    std::pair<bool, std::string> ConfigFactory::_LoadWindSpeedDirection(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            for (const auto &n : node)
            {
                // 创建设备
                WindSpeedDirection dev(n);
                // 比较函数
                auto compare = [&dev](const std::pair<const std::string, WindSpeedDirection> &item)
                {
                    return item.second == dev;
                };
                // 检测是否有重复项
                auto it = std::find_if(wind_speed_directions_.begin(), wind_speed_directions_.end(), compare);
                if (it != wind_speed_directions_.end())
                {
                    result.second = "wind_speed_direction.yaml id or name or port name/slave id is repeated : (" + std::to_string(dev.Id()) + ", " + dev.Name() + ", " + dev.PortName() + ", " + std::to_string(dev.SlaveId()) + ")";
                    result.first = false;
                    return result;
                }
                // 检测串口是否存在
                auto it2 = _serials.find(dev.PortName());
                if (it2 == _serials.end())
                {
                    result.second = "wind_speed_direction.yaml Port name is not exist : " + dev.PortName();
                    result.first = false;
                    return result;
                }

                // 判断是否是modbus
                if (!it2->second.IsModbus())
                {
                    result.second = "wind_speed_direction.yaml Port name is not modbus : " + dev.PortName();
                    result.first = false;
                    return result;
                }

                wind_speed_directions_.emplace(dev.Name(), dev);
            }
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

    // 风速风向
    std::pair<bool, std::string> ConfigFactory::_LoadTemperatureHumidity(const fs::path &&path)
    {
        YAML::Node node;
        std::pair<bool, std::string> result;
        try
        {
            // 串口配置文件
            node = YAML::LoadFile(path);
            for (const auto &n : node)
            {
                // 创建设备
                TemperatureHumidity dev(n);
                // 比较函数
                auto compare = [&dev](const std::pair<const std::string, TemperatureHumidity> &item)
                {
                    return item.second == dev;
                };
                // 检测是否有重复项
                auto it = std::find_if(temperature_humiditys_.begin(), temperature_humiditys_.end(), compare);
                if (it != temperature_humiditys_.end())
                {
                    result.second = "temperature_humidity.yaml id or name or port name/slave id is repeated : (" + std::to_string(dev.Id()) + ", " + dev.Name() + ", " + dev.PortName() + ", " + std::to_string(dev.SlaveId()) + ")";
                    result.first = false;
                    return result;
                }
                // 检测串口是否存在
                auto it2 = _serials.find(dev.PortName());
                if (it2 == _serials.end())
                {
                    result.second = "temperature_humidity.yaml Port name is not exist : " + dev.PortName();
                    result.first = false;
                    return result;
                }

                // 判断是否是modbus
                if (!it2->second.IsModbus())
                {
                    result.second = "temperature_humidity.yaml Port name is not modbus : " + dev.PortName();
                    result.first = false;
                    return result;
                }

                temperature_humiditys_.emplace(dev.Name(), dev);
            }
        }
        catch (const YAML::Exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }
        catch (const std::exception &e)
        {
            result.first = false;
            result.second = e.what();
            return result;
        }

        result.first = true;
        return result;
    }

}