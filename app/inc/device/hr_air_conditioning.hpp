#pragma once
#include <string>
#include <cstdint>
#include <hr_modbus_rtu.hpp>

namespace hr::device
{

    class AirConditioning
    {
    public:
        struct Status
        {
            // 柜温
            int16_t cabinet_temperature = 0;
            // 零度
            int16_t freezing_point = 0;
            // 湿度
            int16_t humidity = 0;
        };

        struct Alarm
        {
            // 机组运行状态
            uint16_t status;
            // 故障信息
            uint16_t fault;
        };

        // 温度上下限
        struct TemperatureLimit
        {
            // 制冷上下限
            uint16_t cooling_down_limit = 0;
            uint16_t cooling_up_limit = 0;

            // 制热上下限
            uint16_t heating_down_limit = 0;
            uint16_t heating_up_limit = 0;
        };
        struct TemperatureSetting
        {
            /* 0x400 */
            uint16_t TS; /* 设定温度               范围 32 ℃（固定）         */
            /* 0x401 */
            uint16_t TB; /* 超温报警值             0 或 20~70 ℃               */
            /* 0x402 */
            uint16_t T1; /* 用户设定温度下限           5 ~ (TS-1) ℃               */
            /* 0x403 */
            uint16_t T2; /* 用户设定温度上限           (TS+1) ~ 55 ℃              */
            /* 0x404 */
            uint16_t TC; /* 温控回差               0~5 ℃                      */
            /* 0x405 */
            struct
            {
                uint8_t C0 : 1;  /* 0=屏蔽 c1/c2 报警显示  1=启用报警（不输出触点）    */
                uint8_t rsv : 7; /* 保留                                                   */
            };
            /* 0x406 */
            uint16_t TA; /* 最高显示温度           30~99 ℃                     */
            /* 0x407 */
            uint16_t DS; /* 加热类型  0=无 1=热泵 2=电加热                        */
            /* 0x408 */
            uint16_t US; /* 制热温度下限               0 ~ (Ud-1) ℃  （ds=0 时隐藏）*/
            /* 0x409 */
            uint16_t UD; /* 制热温度上限               Ud ~ (TS-tc-1) ℃             */
            /* 0x40A */
            uint16_t T0;                  /* 除湿阈值  0=无除湿  20~99 %RH                         */
            uint16_t cooling_temperature; // 制冷温度
            uint16_t heating_temperature; // 制热温度
        };

    private:
        std::string _name;

    public:
        AirConditioning(std::string name) : _name(name) {}
        virtual ~AirConditioning() {}

        std::string GetName() { return _name; }

        // // 设定温度
        // virtual std::pair<bool, int> SetTargetTemperature(int16_t temperature) = 0;
        // // 读取设定的温度
        // virtual std::pair<bool, int> ReadTargetTemperature(int16_t &temperature) = 0;
        // // 设定超温报警
        // virtual std::pair<bool, int> SetTemperatureAlarm(int16_t alarm) = 0;
        // // 设定温度回差
        // virtual std::pair<bool, int> SetTemperatureDifferential(int16_t differential) = 0;
        // 读取运行状态信息
        virtual std::pair<bool, int> ReadStatus(Status &status) = 0;
        // 读取报警信息
        // virtual std::pair<bool, int> ReadAlarm(Alarm &alarm) = 0;

        // // 设置制冷上下限
        // virtual std::pair<bool, int> SetCoolingLimit(uint16_t up_limit, uint16_t down_limit) = 0;
        // // 设定制热上下限
        // virtual std::pair<bool, int> SetHeatingLimit(uint16_t up_limit, uint16_t down_limit) = 0;
        // // 读取温度上下限
        // virtual std::pair<bool, int> ReadTemperatureLimit(TemperatureLimit &limit) = 0;
        /*
         * 以上接口为了兼容老设备，新设备可以直接使用下面的接口
         */
        // 读温度回差
        virtual std::pair<bool, int> ReadTemperatureDifferential(uint16_t &differential) = 0;
        virtual std::pair<bool, int> ReadUs(uint16_t &us) = 0;
        // // 设置制冷点
        // virtual std::pair<bool, int> SetCoolingPoint(uint16_t point, uint16_t differential) = 0;
        // 设置制热起点
        // virtual std::pair<bool, int> SetHeatingStartPoint(uint16_t point) = 0;
        // // 　设置制热结束点
        // virtual std::pair<bool, int> SetHeatingEndPoint(uint16_t point) = 0;
        // // 除湿点
        // virtual std::pair<bool, int> SetDehumidificationPoint(uint16_t point) = 0;
        // 设定制冷点
        virtual std::pair<bool, int> SetCoolingTemperature(uint16_t temperature) = 0;
        // 设定制热点
        virtual std::pair<bool, int> SetHeatingTemperature(uint16_t temperature) = 0;
        virtual std::pair<bool, int> SetHeatingTemperatureEnd(uint16_t temperature, uint16_t differential) = 0;
        // 温度设置信息
        virtual std::pair<bool, int> ReadTemperatureSetting(TemperatureSetting &setting) = 0;
    };

}