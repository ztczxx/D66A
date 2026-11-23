#pragma once

#include <string>
#include <cstdint>
#include <hr_modbus_rtu.hpp>

namespace hr::device
{

    class ModbusRtuSM45BL
    {

    public:
        struct Config
        {
            uint16_t id;
            std::string name;
            std::string port_type;
            std::string port_name;
            uint8_t slave_id;
            bool is_enable;
        };
        struct Status
        {
            uint8_t status;
            float angle;
        };

    private:
        std::shared_ptr<Config> _config_ptr;
        std::shared_ptr<ModbusRtu> _modbus_rtu_ptr;
        std::pair<bool, int> _SetSlaveAddress()
        {
            return _modbus_rtu_ptr->SetSlaveAddress(_config_ptr->slave_id);
        }

    public:
        ModbusRtuSM45BL() = delete;
        ModbusRtuSM45BL(Config &config, std::shared_ptr<ModbusRtu> modbus_rtu) : _config_ptr(std::make_shared<Config>(config)), _modbus_rtu_ptr(modbus_rtu) {}
        ~ModbusRtuSM45BL() {}

        const std::shared_ptr<Config> GetConfig() const { return _config_ptr; }

        // 运行到角度
        // 角度 angle: -180 ~ 180
        // 速度 speed: 65535 单位时间（每秒）内运动的步数，50步/秒= 0.732 RPM(圈每分钟），上电由“速度默认值（406）”赋值
        // 加速度 acc: 如设置为10 则按1000步每秒平方的加减速度变速,上电由“加速度默认值（405）”赋值
        // 力矩百分比 torque_percent: 0-1000 0% ~ 100% 用户可程序修改此值来控制最大扭矩的输出 上电初始值会由“扭矩限制默认值（404）”赋值，
        std::pair<bool, int> RunToAngle(int16_t angle, uint16_t acc = 405, uint16_t speed = 406, int16_t torque_percent = 404);

        // 获得舵机状态
        std::pair<bool, int> GetStatus(Status &status);

        // 设置原点
        std::pair<bool, int> SetOrigin();

        // 打开扭矩输出
        std::pair<bool,int> EnableTorque(uint16_t val);

    };

}
