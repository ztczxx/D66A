#include "hr_device.hpp"

#include "hr_config.hpp"
namespace hr::device
{
    std::unordered_map<std::string, std::shared_ptr<ModbusRtu>> DeviceFactory::_modbus_rtus;                      ///< modbus rtu设备
    std::unordered_map<uint16_t, std::shared_ptr<Servo>> DeviceFactory::_servos;                                  ///< 伺服设备（后期可能会改成多态，支持多种通讯类型的伺服）
    std::shared_ptr<BatteryCabin> DeviceFactory::_batteryCabin;                                                   ///< 电池舱
    std::shared_ptr<ControlBoard> DeviceFactory::_controlBoard;                                                   ///< 控制板
    std::unordered_map<std::string, std::shared_ptr<AirConditioning>> DeviceFactory::_air_conditionings;          ///< 空调设备
    std::unordered_map<std::string, std::shared_ptr<WindSpeedDirection>> DeviceFactory::wind_speed_directions_;   ///< 风速风向
    std::unordered_map<std::string, std::shared_ptr<TemperatureHumidity>> DeviceFactory::temperature_humidities_; ///< 温度湿度
    std::unordered_map<uint16_t, std::shared_ptr<ModbusRtuSM45BL>> DeviceFactory::sm45bls_;                       ///< SM45BL

    std::pair<bool, std::string> DeviceFactory::_InitModbusRtu()
    {
        // 获得串口配置
        auto serial_configs = hr::config::ConfigFactory::GetSerials();

        // 创建modbus_rtu设备
        for (auto &serial_config : serial_configs)
        {

            if (!serial_config.second.IsEnable())
            {
                continue;
            }
            ModbusRtu::Config config{
                name : serial_config.first,
                device : serial_config.second.Device(),
                baud : serial_config.second.Baud(),
                data_bits : serial_config.second.DataBits(),
                stop_bits : serial_config.second.StopBits(),
                parity : serial_config.second.Parity(),
                is_enable : serial_config.second.IsEnable(),
            };

            std::shared_ptr<ModbusRtu> modbus_rtu = std::make_shared<ModbusRtu>(config);
            if (config.is_enable)
            {
                std::pair<bool, int> res = modbus_rtu->Connect();
                if (!res.first)
                {
                    return std::make_pair(false, "(Serial: " + config.name + ")" + " connect failed: " + modbus_strerror(res.second));
                }
            }
            _modbus_rtus.emplace(serial_config.first, modbus_rtu);
        }
        return std::make_pair(true, "");
    }

    std::pair<bool, std::string> DeviceFactory::_InitServo()
    {
        // 获得伺服配置
        auto servo_configs = hr::config::ConfigFactory::GetServos();
        // 创建modbus_rtu设备
        for (auto &servo_config : servo_configs)
        {

            ModbusRtuServo::Config config{
                id : servo_config.first,
                name : servo_config.second.Name(),
                port_type : servo_config.second.PortType(),
                port_name : servo_config.second.PortName(),
                slave_id : servo_config.second.SlaveId(),
                is_enable : servo_config.second.IsEnable(),
            };

            // 查找对应的modbus_rtu
            auto it = _modbus_rtus.find(config.port_name);
            if (it == _modbus_rtus.end())
            {
                return std::make_pair(false, "(Servo: " + config.name + ")" + " modbus rtu not found");
            }

            std::shared_ptr<ModbusRtuServo> modbus_rtu_servo = std::make_shared<ModbusRtuServo>(config, it->second);
            _servos.emplace(servo_config.first, modbus_rtu_servo);
        }

        return std::make_pair(true, "");
    }

    std::pair<bool, std::string> DeviceFactory::_InitBatteryCabin()
    {
        // 获得电池组配置
        auto battery_group_configs = hr::config::ConfigFactory::GetBatteryGroups();

        // 构造电池舱要使用的电池组
        std::unordered_map<uint16_t, std::shared_ptr<BatteryGroup>> batteryGroups;
        // 创建modbus_rtu设备
        for (auto &battery_group_config : battery_group_configs)
        {
            BatteryGroup::Config config;
            auto batterys = battery_group_config.second.Batteries();
            for (auto &battery : batterys)
            {
                config._battery_infos.emplace_back(BatteryGroup::BatteryInfo{battery.Id(),
                                                                             battery.Name(),
                                                                             battery.IsEnable(),
                                                                             battery.Owners()});
            }
            config.id = battery_group_config.second.Id();
            config.name = battery_group_config.second.Name();
            config.register_address = battery_group_config.second.RegisterAddress();
            config.serial_name = battery_group_config.second.SerialName();
            config.slave_id = battery_group_config.second.SlaveId();
            config.is_enable = battery_group_config.second.IsEnable();

            // 查找对应的modbus_rtu
            auto it = _modbus_rtus.find(config.serial_name);
            if (it == _modbus_rtus.end())
            {
                return std::make_pair(false, "(BatteryGroup: " + config.name + ")" + " modbus rtu not found");
            }

            batteryGroups.emplace(battery_group_config.second.Id(), std::make_shared<BatteryGroup>(config, it->second));
        }

        _batteryCabin = std::make_shared<BatteryCabin>(batteryGroups);

        return std::make_pair(true, "");
    }

    std::pair<bool, std::string> DeviceFactory::_InitControlBoard()
    {

        // 获得控制板配置
        auto control_board_config = hr::config::ConfigFactory::GetControlBoard();
        ControlBoard::Config config{
            serial_name : control_board_config->SerialName(),
            slave_id : control_board_config->SlaveId(),
        };
        // 　初始化线圈
        auto coils_config = control_board_config->Coils();
        config.coils.base_address = coils_config.base_address;
        config.coils.port_count = coils_config.port_count;
        for (auto &coils_config_port : coils_config.ports)
        {
            config.coils.ports.emplace(coils_config_port.first, ControlBoard::CoilsPort{coils_config_port.second.name,
                                                                                        coils_config_port.second.index,
                                                                                        coils_config_port.second.default_value,
                                                                                        coils_config_port.second.is_enable,
                                                                                        coils_config_port.second.notes});
        }

        // 　初始化离
        auto discrete_inputs_config = control_board_config->DiscreteInputs();
        config.discrete_inputs.base_address = discrete_inputs_config.base_address;
        config.discrete_inputs.port_count = discrete_inputs_config.port_count;
        for (auto &discrete_inputs_config_port : discrete_inputs_config.ports)
        {
            config.discrete_inputs.ports.emplace(discrete_inputs_config_port.first, ControlBoard::DiscreteInputsPort{discrete_inputs_config_port.second.name,
                                                                                                                     discrete_inputs_config_port.second.index,
                                                                                                                     discrete_inputs_config_port.second.is_enable,
                                                                                                                     discrete_inputs_config_port.second.notes});
        }
        // 初始化输入寄存器
        auto input_registers_config = control_board_config->InputRegisters();
        config.input_registers.base_address = input_registers_config.base_address;
        config.input_registers.register_count = input_registers_config.register_count;
        for (auto &input_registers_config_port : input_registers_config.registers)
        {
            config.input_registers.registers.emplace(input_registers_config_port.first, ControlBoard::InputRegister{input_registers_config_port.second.name,
                                                                                                                    input_registers_config_port.second.register_index,
                                                                                                                    input_registers_config_port.second.size,
                                                                                                                    input_registers_config_port.second.is_enable,
                                                                                                                    input_registers_config_port.second.notes});
        }

        // 查找对应的modbus_rtu
        auto it = _modbus_rtus.find(config.serial_name);
        if (it == _modbus_rtus.end())
        {
            return std::make_pair(false, "(ControlBoard: " + config.serial_name + ")" + " modbus rtu not found");
        }

        _controlBoard = std::make_shared<ControlBoard>(config, it->second);

        return std::make_pair(true, "");
    }

    std::pair<bool, std::string> DeviceFactory::_InitAirConditioning()
    {
        // 获得伺服配置
        auto air_conditioning_configs = hr::config::ConfigFactory::GetAirConditionings();
        // 创建modbus_rtu设备
        for (auto &air_conditioning_config : air_conditioning_configs)
        {

            ModbusRtuAirConditioning::Config config{
                id : air_conditioning_config.second.Id(),
                name : air_conditioning_config.second.Name(),
                serial_name : air_conditioning_config.second.SerialName(),
                slave_id : air_conditioning_config.second.SlaveId(),
                is_enable : air_conditioning_config.second.IsEnable(),
            };

            // 查找对应的modbus_rtu
            auto it = _modbus_rtus.find(config.serial_name);
            if (it == _modbus_rtus.end())
            {
                return std::make_pair(false, "(AirConditioning: " + config.name + ")" + " modbus rtu not found");
            }

            _air_conditionings.emplace(config.name, std::make_shared<ModbusRtuAirConditioning>(config, it->second));
        }

        return std::make_pair(true, "");
    }

    std::pair<bool, std::string> DeviceFactory::_InitWindSpeedDirection()
    {
        // 获得配置
        auto configs = hr::config::ConfigFactory::GetWindSpeedDirections();
        // 创建modbus_rtu设备
        for (auto &[key, val] : configs)
        {

            WindSpeedDirection::Config config{
                id : val.Id(),
                name : val.Name(),
                port_name : val.PortName(),
                slave_id : val.SlaveId(),
            };

            // 查找对应的modbus_rtu
            auto it = _modbus_rtus.find(config.port_name);
            if (it == _modbus_rtus.end())
            {
                return std::make_pair(false, "(WindSpeedDirection: " + config.name + ")" + " modbus rtu not found");
            }

            wind_speed_directions_.emplace(config.name, std::make_shared<WindSpeedDirection>(config, it->second));
        }

        return std::make_pair(true, "");
    }
    std::pair<bool, std::string> DeviceFactory::_InitTemperatureHumidity()
    {
        // 获得配置
        auto configs = hr::config::ConfigFactory::GetTemperatureHumiditys();
        // 创建modbus_rtu设备
        for (auto &[key, val] : configs)
        {

            TemperatureHumidity::Config config{
                id : val.Id(),
                name : val.Name(),
                port_name : val.PortName(),
                slave_id : val.SlaveId(),
            };

            // 查找对应的modbus_rtu
            auto it = _modbus_rtus.find(config.port_name);
            if (it == _modbus_rtus.end())
            {
                return std::make_pair(false, "(TemperatureHumidity: " + config.name + ")" + " modbus rtu not found");
            }

            temperature_humidities_.emplace(config.name, std::make_shared<TemperatureHumidity>(config, it->second));
        }

        return std::make_pair(true, "");
    }

    std::pair<bool, std::string> DeviceFactory::_InitSM45BL()
    {
        // 获得伺服配置
        auto const sm45bl_configs = hr::config::ConfigFactory::GetSm45Bls();
        // 创建modbus_rtu设备
        for (auto &[id, mc] : sm45bl_configs)
        {

            ModbusRtuSM45BL::Config config{
                id : mc.Id(),
                name : mc.Name(),
                port_type : mc.PortType(),
                port_name : mc.PortName(),
                slave_id : mc.SlaveId(),
                is_enable : mc.IsEnable(),
            };

            // 查找对应的modbus_rtu
            auto it = _modbus_rtus.find(config.port_name);
            if (it == _modbus_rtus.end())
            {
                return std::make_pair(false, "(SM45BL: " + config.name + ")" + " modbus rtu not found");
            }

            std::shared_ptr<ModbusRtuSM45BL> modbus_rtu_sm45bl = std::make_shared<ModbusRtuSM45BL>(config, it->second);
            sm45bls_.emplace(config.id, modbus_rtu_sm45bl);
        }

        return std::make_pair(true, "");
    }

    std::pair<bool, std::string> DeviceFactory::Init()
    {

        std::pair<bool, std::string> result;
        // 初始化modbus_rtu设备
        result = _InitModbusRtu();
        if (result.first == false)
        {
            result.second = "Init modbus rtu failed: " + result.second;
            return result;
        }

        result = _InitServo();
        if (result.first == false)
        {
            result.second = "Init servo failed: " + result.second;
            return result;
        }

        result = _InitBatteryCabin();
        if (result.first == false)
        {
            result.second = "Init battery cabin failed: " + result.second;
            return result;
        }

        result = _InitControlBoard();
        if (result.first == false)
        {
            result.second = "Init control board failed: " + result.second;
            return result;
        }

        result = _InitAirConditioning();
        if (result.first == false)
        {
            result.second = "Init air conditioning failed: " + result.second;
            return result;
        }

        result = _InitWindSpeedDirection();
        if (result.first == false)
        {
            result.second = "Init wind speed direction failed: " + result.second;
            return result;
        }

        result = _InitTemperatureHumidity();
        if (result.first == false)
        {
            result.second = "Init temperature humidity failed: " + result.second;
            return result;
        }

        result = _InitSM45BL();
        if (result.first == false)
        {
            result.second = "Init sm45bl failed: " + result.second;
            return result;
        }

        return std::make_pair(true, "");
    }

}