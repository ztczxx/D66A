#ifndef __HR_DEVICE_HPP__
#define __HR_DEVICE_HPP__

#include "hr_modbus_rtu.hpp"
#include "hr_modbus_rtu_servo.hpp"
#include "hr_battery.hpp"
#include "hr_control_board.hpp"
#include <utility>
#include <string>
#include <unordered_map>
#include "hr_servo.hpp"
#include "hr_air_conditioning.hpp"
#include "hr_modbus_rtu_air_conditioning.hpp"
#include "hr_wind_speed_direction.hpp"
#include "hr_temperature_humidity.hpp"
#include "hr_modbus_sm45bl_mb.hpp"
namespace hr::device
{
    class DeviceFactory
    {
    private:
        static std::unordered_map<std::string, std::shared_ptr<ModbusRtu>> _modbus_rtus;             ///< modbus rtu设备
        static std::unordered_map<uint16_t, std::shared_ptr<Servo>> _servos;                         ///< 伺服设备
        static std::shared_ptr<BatteryCabin> _batteryCabin;                                          ///< 电池舱
        static std::shared_ptr<ControlBoard> _controlBoard;                                          ///< 控制板
        static std::unordered_map<std::string, std::shared_ptr<AirConditioning>> _air_conditionings; ///< 空调设备

        static std::unordered_map<std::string, std::shared_ptr<WindSpeedDirection>> wind_speed_directions_;   ///< 风速风向
        static std::unordered_map<std::string, std::shared_ptr<TemperatureHumidity>> temperature_humidities_; ///< 温度湿度
        static std::unordered_map<uint16_t, std::shared_ptr<ModbusRtuSM45BL>> sm45bls_;                       ///< 舵机

        static std::pair<bool, std::string> _InitModbusRtu();
        static std::pair<bool, std::string> _InitServo();
        static std::pair<bool, std::string> _InitBatteryCabin();
        static std::pair<bool, std::string> _InitControlBoard();
        static std::pair<bool, std::string> _InitAirConditioning();
        static std::pair<bool, std::string> _InitWindSpeedDirection();
        static std::pair<bool, std::string> _InitTemperatureHumidity();
        static std::pair<bool, std::string> _InitSM45BL();

    public:
        DeviceFactory() = delete;

        // 初始化设备
        static std::pair<bool, std::string> Init();

        static std::shared_ptr<Servo> GetServo(uint16_t id)
        {
            return _servos.at(id);
        }

        static std::unordered_map<uint16_t, std::shared_ptr<Servo>> &GetServos()
        {
            return _servos;
        }

        static std::shared_ptr<BatteryCabin> GetBatteryCabin()
        {
            return _batteryCabin;
        }

        static std::shared_ptr<ControlBoard> GetControlBoard()
        {
            return _controlBoard;
        }

        static std::unordered_map<std::string, std::shared_ptr<AirConditioning>> &GetAirConditionings()
        {
            return _air_conditionings;
        }

        static std::unordered_map<std::string, std::shared_ptr<WindSpeedDirection>> &GetWindSpeedDirections()
        {
            return wind_speed_directions_;
        }

        static std::unordered_map<std::string, std::shared_ptr<TemperatureHumidity>> &GetTemperatureHumidities()
        {
            return temperature_humidities_;
        }

        static std::unordered_map<uint16_t, std::shared_ptr<ModbusRtuSM45BL>> &GetSm45Bls()
        {
            return sm45bls_;
        }
        static std::shared_ptr<ModbusRtuSM45BL> GetSm45Bl(uint16_t id)
        {
            return sm45bls_.at(id);
        }
    };

}
#endif // __HR_DEVICE_HPP__