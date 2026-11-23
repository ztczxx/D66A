#include "hr_command_thread.hpp"

#include <functional>
#include <future>
#include <iostream>
#include <zmq.hpp>

#include <thrift/concurrency/ThreadManager.h>
#include <thrift/concurrency/ThreadFactory.h>
#include <thrift/protocol/TBinaryProtocol.h>
#include <thrift/server/TThreadPoolServer.h>
#include <thrift/transport/TServerSocket.h>
#include <thrift/transport/TBufferTransports.h>

using namespace apache::thrift;
using namespace apache::thrift::protocol;
using namespace apache::thrift::transport;
using namespace apache::thrift::server;
using namespace apache::thrift::concurrency;
using std::shared_ptr;

// thrify

#include "Service.h"

#include "hr_device.hpp"
#include "hr_store.hpp"
#include "hr_config.hpp"
#include "hr_logger.hpp"
#include "hr_command.hpp"
#include "air_conditioning_util.hpp"
#include <chrono>

using namespace ::apache::thrift;
using namespace ::hr::service;

#include <boost/algorithm/string.hpp>
#include "hr_device.hpp"
#include "hr_action_set_pos.hpp"

// 服务实现类
class ServiceHandler : virtual public ServiceIf
{
public:
    ServiceHandler()
    {
        // Your initialization goes here
    }

    // 命令服务
    void Command(CommandResponse &_return, const CommandRequest &request)
    {
        LDEBUG("Rpc service Command request {} {}", request.command, request.data);
        if (request.command == "set_debug_true")
        {
            LINFO("Rpc service Command set debug true");
            hr::store::StoreFactory::GetState()->SetDebug(true);
            _return.code = 0;
            return;
        }

        if (request.command == "set_debug_false")
        {
            LINFO("Rpc service Command set debug false");
            hr::store::StoreFactory::GetState()->SetDebug(false);
            _return.code = 0;
            return;
        }

        // 停止命令
        if (request.command == "stop")
        {
            LINFO("Rpc service Command send stop signal");
            hr::store::StoreFactory::GetState()->SendStopSignal();
            _return.code = 0;
            return;
        }

        // 执行恢复命令
        if (request.command == "restore")
        {
            // 运行恢复命令
            int ret = hr::store::StoreFactory::GetState()->RunCommandRestoring();

            if (ret != 0)
            {
                _return.code = -1;
                return;
            }
            // 恢复伺服和舵机位置
            std::thread t([]()
                          {
                              // 执行命令
                              LDEBUG("=====开始执行恢复命令=====");
                              hr::command::cmd_recover(); // 恢复命令
                          });
            t.detach();
            return;
        }

        // 执行恢复执行
        if (request.command == "resume_run")
        {
            LINFO("Rpc service Command resume run");
            int ret = hr::store::StoreFactory::GetState()->RunResumeCommandState();
            if (ret != 0)
            {
                _return.code = -1;
                return;
            }
            // 创建一个新的线程执行命令
            std::thread t([]()
                          {
                              // 执行命令
                              LDEBUG("=====开始执行继续运行命令=====");
                              hr::command::resume_run(); // 恢复执行命令
                          });
            t.detach();

            _return.code = 0;
            return;
        }

        auto cmd = hr::config::ConfigFactory::GetCommand();
        auto [is_find, run_cmd_ptr] = cmd->GetCommand(request.command);
        if (!is_find)
        {
            LERROR("Rpc service Command not find command {}", request.command);
            _return.code = -1; // 命令不存在
            return;
        }

        std::string task_id = request.data;
        // 　获得命令限制
        LINFO("Rpc service Command run command {}", request.command);
        // 设置运行命令状态
        if (hr::store::StoreFactory::GetState()->RunCommandState(run_cmd_ptr, task_id) != 0)
        {
            LERROR("Rpc service Command run command {} error", request.command);
            _return.code = -2;
            return;
        }

        // 创建一个新的线程执行命令
        std::thread t([run_cmd_ptr, task_id]()
                      {
            // 执行命令
            LDEBUG("=====开始执行全部命令组=====");
            hr::command::cmd_exec(run_cmd_ptr, task_id); });
        t.detach();
        _return.code = 0;
    }

    // 设备状态服务
    void DeviceStatus(DeviceStatusRsponse &_return, const DeviceStatusRequest &request)
    {
        try
        {
            DigitalInput digital_input;
            DigitalOutput digital_output;
            DistanceSensor distance_sensor;
            DistanceSensor distance_sensor2;
            Servo servo;
            Battery battery;
            WindSpeedDirection wind_speed_direction;
            TemperatureHumidity temperature_humidity;
            ClampingJaw clamping_jaw;
            ServoFailRate servo_fail_rate;
            ServoPos servo_pos;
            Sm45Bl sm45bl;
            AirConditioning air_conditioning;
            HandOrigin hand_origin;
            UavCalibration y_calibration; // y 校准值
            UavCalibration z_calibration; // Z 校准值
            LDEBUG("Rpc service DeviceStatus");
            auto cache = hr::store::StoreFactory::GetCache();

            {
                // Ｙ校准值
                auto [cache_value_ptr, code] = cache->Get("y_calibration");
                y_calibration.__set_code(code);
                if (code < 0)
                {
                    y_calibration.__set_is_valid(false);
                }
                else
                {
                    try
                    {
                        if (cache_value_ptr == nullptr)
                        {
                            y_calibration.__set_is_valid(false);
                            y_calibration.__set_value(0);
                        }
                        else
                        {
                            y_calibration.__set_is_valid(true);
                            std::vector<std::string> results;
                            boost::split(results, *cache_value_ptr, [](char c)
                                         { return c == ','; });
                            if (results.size() != 5)
                            {
                                LERROR("Invalid calibration data format {}", *cache_value_ptr);
                                // 参数错误
                                y_calibration.__set_code(-7);
                                y_calibration.__set_is_valid(false);
                                _return.__set_y_calibration(y_calibration);
                                return;
                            }

                            y_calibration.__set_code(0);
                            y_calibration.__set_is_valid(true);
                            y_calibration.__set_zero_value(std::atol(results[0].c_str()));
                            y_calibration.__set_tolerance(std::atol(results[1].c_str()));
                            y_calibration.__set_mm_value(std::atol(results[2].c_str()));
                            y_calibration.__set_value(std::atol(results[3].c_str()));
                            y_calibration.__set_ts(std::atol(results[4].c_str()));
                        }
                    }
                    catch (const std::exception &e)
                    {
                        y_calibration.__set_code(-7);
                        y_calibration.__set_is_valid(false);
                    }
                }
                _return.__set_y_calibration(y_calibration);
            }

            {
                // Ｚ校准值
                auto [cache_value_ptr, code] = cache->Get("z_calibration");
                z_calibration.__set_code(code);
                if (code < 0)
                {
                    z_calibration.__set_is_valid(false);
                }
                else
                {
                    try
                    {
                        if (cache_value_ptr == nullptr)
                        {
                            z_calibration.__set_is_valid(false);
                            z_calibration.__set_value(0);
                        }
                        else
                        {
                            z_calibration.__set_is_valid(true);
                            std::vector<std::string> results;
                            boost::split(results, *cache_value_ptr, [](char c)
                                         { return c == ','; });
                            if (results.size() != 5)
                            {
                                LERROR("Invalid calibration data format {}", *cache_value_ptr);
                                // 参数错误
                                z_calibration.__set_code(-7);
                                z_calibration.__set_is_valid(false);
                                _return.__set_z_calibration(z_calibration);
                                return;
                            }

                            z_calibration.__set_code(0);
                            z_calibration.__set_is_valid(true);
                            z_calibration.__set_zero_value(std::atol(results[0].c_str()));
                            z_calibration.__set_tolerance(std::atol(results[1].c_str()));
                            z_calibration.__set_mm_value(std::atol(results[2].c_str()));
                            z_calibration.__set_value(std::atol(results[3].c_str()));
                            z_calibration.__set_ts(std::atol(results[4].c_str()));
                        }
                    }
                    catch (const std::exception &e)
                    {
                        z_calibration.__set_code(-7);
                        z_calibration.__set_is_valid(false);
                    }
                }
                _return.__set_z_calibration(z_calibration);
            }
            {
                // 距离传感器
                auto [distance_sensor_ptr, code] = cache->Get("distance_sensor");
                distance_sensor.__set_code(code);
                if (code < 0)
                {
                    distance_sensor.__set_is_valid(false);
                }
                else
                {
                    try
                    {
                        if (distance_sensor_ptr == nullptr)
                        {
                            distance_sensor.__set_is_valid(false);
                            distance_sensor.__set_value(0);
                        }
                        else
                        {
                            distance_sensor.__set_is_valid(true);
                            distance_sensor.__set_value(std::atol(distance_sensor_ptr->c_str()));
                        }
                    }
                    catch (const std::exception &e)
                    {
                        distance_sensor.__set_code(-7);
                        distance_sensor.__set_is_valid(false);
                    }
                }
                _return.__set_distance_sensor(distance_sensor);
            }
            {
                // 距离传感器2
                auto [distance_sensor_ptr, code] = cache->Get("distance_sensor2");
                distance_sensor2.__set_code(code);
                if (code < 0)
                {
                    distance_sensor2.__set_is_valid(false);
                }
                else
                {
                    try
                    {
                        if (distance_sensor_ptr == nullptr)
                        {
                            distance_sensor2.__set_is_valid(false);
                            distance_sensor2.__set_value(0);
                        }
                        else
                        {
                            distance_sensor2.__set_is_valid(true);
                            distance_sensor2.__set_value(std::atol(distance_sensor_ptr->c_str()));
                        }
                    }
                    catch (const std::exception &e)
                    {
                        distance_sensor2.__set_code(-7);
                        distance_sensor2.__set_is_valid(false);
                    }
                }
                _return.__set_distance_sensor2(distance_sensor2);
            }
            {
                std::vector<InputDict> dict_list;
                auto ports = hr::config::ConfigFactory::GetControlBoard()->DiscreteInputs().ports;
                for (auto &[k, v] : ports)
                {
                    InputDict dict;
                    dict.__set_name(v.name);
                    dict.__set_index(v.index);
                    dict.__set_is_enable(v.is_enable);
                    dict.__set_notes(v.notes);
                    dict_list.push_back(dict);
                }
                digital_input.__set_dict_list(dict_list);

                // 数字输入
                auto [digital_intput_ptr, code] = cache->Get("digital_input");
                digital_input.__set_code(code);
                if (code < 0)
                {
                    digital_input.__set_is_valid(false);
                }
                else
                {
                    if (digital_intput_ptr == nullptr)
                    {
                        digital_input.__set_is_valid(false);
                        digital_input.__set_value("");
                    }
                    else
                    {
                        digital_input.__set_is_valid(true);
                        digital_input.__set_value(*digital_intput_ptr);
                    }
                }
                _return.__set_digital_input(digital_input);
            }
            {
                std::vector<OutputDict> dict_list;
                auto ports = hr::config::ConfigFactory::GetControlBoard()->Coils().ports;
                for (auto &[k, v] : ports)
                {
                    OutputDict dict;
                    dict.__set_name(v.name);
                    dict.__set_index(v.index);
                    dict.__set_is_enable(v.is_enable);
                    dict.__set_notes(v.notes);
                    dict_list.push_back(dict);
                }
                digital_output.__set_dict_list(dict_list);

                // 数字输出
                auto [digital_output_ptr, code] = cache->Get("digital_output");
                digital_output.__set_code(code);
                if (code < 0)
                {
                    digital_output.__set_is_valid(false);
                }
                else
                {
                    if (digital_output_ptr == nullptr)
                    {
                        digital_output.__set_is_valid(true);
                        digital_output.__set_value("");
                    }
                    else
                    {
                        digital_output.__set_is_valid(true);
                        digital_output.__set_value(*digital_output_ptr);
                    }
                }
                _return.__set_digital_output(digital_output);
            }
            {
                std::vector<hr::store::Cache::ServoStatus> servo_status;
                // 伺服电机
                int code = cache->GetServos(servo_status);
                if (code < 0)
                {
                    LERROR("Rpc service GetServos code is {} ", code);
                    servo.__set_code(code);
                    servo.__set_is_valid(false);
                }
                else
                {
                    servo.__set_code(0);
                    servo.__set_is_valid(true);
                    for (auto &servo_status : servo_status)
                    {
                        ServoValue sv;
                        sv.__set_fault_code(servo_status.fault_code);
                        sv.__set_speed(servo_status.speed);
                        sv.__set_position(servo_status.position);
                        sv.__set_servo_id(servo_status.servo_id);
                        sv.__set_torque(servo_status.torque);
                        sv.__set_di(servo_status.di);
                        sv.__set_ts(servo_status.ts);
                        servo.values.push_back(sv);
                    }
                }

                _return.__set_servo(servo);
            }
            {
                std::vector<hr::store::Cache::BatteryStatus> battery_statuses;
                // 伺服电机
                int code = cache->GetBatteries(battery_statuses);
                if (code < 0)
                {
                    LERROR("Rpc service GetBatteries code is {} ", code);
                    battery.__set_code(code);
                    battery.__set_is_valid(false);
                }
                else
                {
                    battery.__set_code(0);
                    battery.__set_is_valid(true);
                    for (auto &battery_status : battery_statuses)
                    {
                        BatteryValue bv;
                        bv.__set_id(battery_status.id);
                        bv.__set_name(battery_status.name);
                        bv.__set_owners(battery_status.owners);
                        bv.__set_level(battery_status.level);
                        bv.__set_temperature(battery_status.temperature);
                        bv.__set_current(battery_status.current);
                        bv.__set_voltage(battery_status.voltage);
                        bv.__set_status_code(battery_status.status_code);
                        bv.__set_storage_cycle(battery_status.storage_cycle);
                        bv.__set_ts(battery_status.ts);
                        battery.values.push_back(std::move(bv));
                    }
                }

                _return.__set_battery(battery);
            }

            // 获得温度湿度
            {
                std::vector<hr::store::Cache::TemperatureHumidityStatus> statuses;
                // 伺服电机
                int code = cache->GetTemperatureHumiditys(statuses);
                if (code < 0)
                {
                    LERROR("Rpc service GetTemperatureHumiditys code is {} ", code);
                    temperature_humidity.__set_code(code);
                    temperature_humidity.__set_is_valid(false);
                }
                else
                {
                    temperature_humidity.__set_code(0);
                    temperature_humidity.__set_is_valid(true);
                    for (auto &status : statuses)
                    {
                        TemperatureHumidityValue value;
                        value.__set_id(status.id);
                        value.__set_name(status.name);
                        value.__set_humidity(status.humidity);
                        value.__set_temperature(status.temperature);
                        temperature_humidity.values.push_back(std::move(value));
                    }
                }

                _return.__set_temperature_humidity(temperature_humidity);
            }

            // 获得风速风向
            {
                std::vector<hr::store::Cache::WindStatus> statuses;
                // 伺服电机
                int code = cache->GetWinds(statuses);
                if (code < 0)
                {
                    LERROR("Rpc service GetWinds code is {} ", code);
                    wind_speed_direction.__set_code(code);
                    wind_speed_direction.__set_is_valid(false);
                }
                else
                {
                    wind_speed_direction.__set_code(0);
                    wind_speed_direction.__set_is_valid(true);
                    for (auto &status : statuses)
                    {
                        WindSpeedDirectionValue value;
                        value.__set_id(status.id);
                        value.__set_name(status.name);
                        value.__set_speed(status.speed);
                        value.__set_direction(status.direction);
                        wind_speed_direction.values.push_back(std::move(value));
                    }
                }

                _return.__set_wind_speed_direction(wind_speed_direction);
            }

            // 获得错误率
            {
                float value = 0.0;
                int res = cache->GetServoFailRate(value);
                if (res < 0)
                {
                    servo_fail_rate.__set_code(res);
                    servo_fail_rate.__set_is_valid(false);
                }
                else
                {
                    servo_fail_rate.__set_code(0);
                    servo_fail_rate.__set_is_valid(true);
                    servo_fail_rate.__set_value(value);
                }

                _return.__set_servo_fail_rate(servo_fail_rate);
            }

            // 获得伺服点位置
            {
                std::unordered_map<std::string, bool> servo_positions;

                int res = hr::store::StoreFactory::GetCache()->GetServoPositions(servo_positions);
                if (res < 0)
                {
                    servo_pos.__set_code(res);
                    servo_pos.__set_is_valid(false);
                    LERROR("ServoPos ERR is  : {}", res);
                }
                else
                {
                    servo_pos.__set_code(res);
                    servo_pos.__set_is_valid(true);
                    std::map<std::string, bool> sp(servo_positions.begin(), servo_positions.end());
                    LERROR("ServoPos Size : {}", sp.size());

                    servo_pos.__set_values(sp);
                }

                _return.__set_servo_pos(servo_pos);
            }
            {
                // 舵机
                std::vector<hr::store::Cache::Sm45blStatus> cache_statuses;
                int code = cache->GetSm45blStatus(cache_statuses);

                if (code == 0)
                {
                    sm45bl.__set_is_valid(true);
                    for (auto &cache_status : cache_statuses)
                    {
                        Sm45BlStatus status;
                        status.__set_id(cache_status.id);
                        status.__set_status(cache_status.status);
                        status.__set_angle(cache_status.angle);
                        sm45bl.statuses.push_back(std::move(status));
                    }
                }
                else
                {
                    sm45bl.__set_is_valid(false);
                }
                sm45bl.__set_code(code);
                _return.__set_sm45bl(sm45bl);
            }

            // 　空调
            //  获得温度湿度
            {
                std::vector<hr::store::Cache::AirTemperatureSetting> temperature_settings;
                // 空调
                int code = cache->GetAirConditionings(temperature_settings);
                if (code < 0)
                {
                    LERROR("Rpc service GetAirConditionings code is {} ", code);
                    air_conditioning.__set_code(code);
                    air_conditioning.__set_is_valid(false);
                }
                else
                {
                    air_conditioning.__set_code(0);
                    air_conditioning.__set_is_valid(true);
                    for (auto &status : temperature_settings)
                    {
                        AirConditioningValue value;
                        value.__set_name(status.name);
                        value.__set_ts(status.ts);
                        value.__set_TS(status.TS);
                        value.__set_TB(status.TB);
                        value.__set_T1(status.T1);
                        value.__set_T2(status.T2);
                        value.__set_TC(status.TC);
                        value.__set_TA(status.TA);
                        value.__set_DS(status.DS);
                        value.__set_US(status.US);
                        value.__set_UD(status.UD);
                        value.__set_T0(status.T0);
                        value.__set_cabinet_temperature(status.cabinet_temperature);
                        value.__set_freezing_point(status.freezing_point);
                        value.__set_humidity(status.humidity);
                        value.__set_cooling_temperature(status.cooling_temperature);
                        value.__set_heating_temperature(status.heating_temperature);

                        air_conditioning.values.push_back(std::move(value));
                    }
                }

                _return.__set_air_conditioning(air_conditioning);
            }

            _return.code = 0;
        }
        catch (const std::exception &err)
        {
            LERROR("Rpc service DeviceStatus error : {}", err.what());
            _return.code = 2;
        }
    }

    void DeviceControl(DeviceControlResponse &_return, const DeviceControlRequest &request)
    {
        if (request.command == "set_air_cooling_temp")
        {
            // name,temperature
            // 设置制冷温度
            std::vector<std::string> results;

            boost::split(results, request.data, [](char c)
                         { return c == ','; });
            if (results.size() != 2)
            {
                LERROR("Set airconditioning cooling temperature service: invalid parameters");
                // 参数错误
                _return.code = -2;
                _return.__set_data("invalid parameters");
                return;
            }

            auto air_conditionings = hr::device::DeviceFactory::GetAirConditionings();
            auto it = air_conditionings.find(results[0]);
            if (it == air_conditionings.end())
            {
                LERROR("Set airconditioning cooling temperature service: The airconditioning is not found");
                _return.code = -1;
                _return.__set_data("airconditioning is not found");
                return;
            }

            try
            {
                uint16_t temperature = atoi(results[1].c_str());
                // auto [valid, code] = (it->second)->SetCoolingTemperature(temperature);
                auto [valid, code] = hr::device::AirConditioningUtil::SetCoolingTemperature((it->second), temperature, 6);
                if (!valid)
                {
                    LERROR("Set airconditioning cooling temperature service: SetCoolingTemperature failed: code: {}", code);
                    _return.code = code;
                    _return.__set_data("airconditioning set cooling temperature fail");
                    return;
                }

                LINFO("Set airconditioning cooling temperature service: The cooling temperature is {}", temperature);
                _return.code = 0;
                _return.__set_data(std::to_string(temperature));
            }
            catch (const std::exception &e)
            {
                LERROR("Set airconditioning cooling temperature service: The cooling temperature is not number");
                _return.code = -3;
                _return.__set_data("The cooling temperature is not number");
                return;
            }
        }
        else if (request.command == "set_air_heating_temp")
        {
            // name,temperature
            // 设置制冷温度
            std::vector<std::string> results;

            boost::split(results, request.data, [](char c)
                         { return c == ','; });
            if (results.size() != 2)
            {
                LERROR("Set airconditioning heating temperature service: invalid parameters");
                // 参数错误
                _return.code = -2;
                _return.__set_data("invalid parameters");
                return;
            }

            auto air_conditionings = hr::device::DeviceFactory::GetAirConditionings();
            auto it = air_conditionings.find(results[0]);
            if (it == air_conditionings.end())
            {
                LERROR("Set airconditioning heating temperature service: The airconditioning is not found");
                _return.code = -1;
                _return.__set_data("airconditioning is not found");
                return;
            }

            try
            {
                uint16_t temperature = atoi(results[1].c_str());
                // auto [valid, code] = (it->second)->SetHeatingTemperature(temperature);
                auto [valid, code] = hr::device::AirConditioningUtil::SetHeatingTemperature((it->second), temperature, 6);
                if (!valid)
                {
                    LERROR("Set airconditioning heating temperature service: SetHeatingTemperature failed: code: {}", code);
                    _return.code = code;
                    _return.__set_data("airconditioning set heating temperature fail");
                    return;
                }

                LINFO("Set airconditioning heating temperature service: The heating temperature is {}", temperature);
                _return.code = 0;
                _return.__set_data(std::to_string(temperature));
            }
            catch (const std::exception &e)
            {
                LERROR("Set airconditioning heating temperature service: The heating temperature is not number");
                _return.code = -3;
                _return.__set_data("The heating temperature is not number");
                return;
            }
        }
        else if (request.command == "sm45bl_set_angle")
        {
            auto sm45bls = hr::device::DeviceFactory::GetSm45Bls();

            try
            {
                // 设置空调温度
                std::vector<std::string> results;
                // 解析data参数 uint8_t id  int16_t angle, uint16_t acc, uint16_t speed, int16_t torque_percent
                boost::split(results, request.data, [](char c)
                             { return c == ','; });
                if (results.size() != 5)
                {
                    LERROR("Set sm45bl angle service: invalid parameters");
                    // 参数错误
                    _return.code = -2;
                    _return.__set_data("invalid parameters");
                    return;
                }
                uint8_t id = atoi(results[0].c_str());
                int16_t angle = atoi(results[1].c_str());
                uint16_t acc = atoi(results[2].c_str());
                uint16_t speed = atoi(results[3].c_str());
                int16_t torque_percent = atoi(results[4].c_str());

                auto it = sm45bls.find(id);
                if (it == sm45bls.end())
                {
                    LERROR("Set sm45bl angle service: The sm45bl is not found");
                    _return.code = -1;
                    _return.__set_data("sm45bl is not found");
                    return;
                }
                auto [valid, code] = (it->second)->RunToAngle(angle, acc, speed, torque_percent);
                if (!valid)
                {
                    LERROR("Set sm45bl angle service: RunToAngle failed: code: {}", code);
                    _return.code = code;
                    _return.__set_data("sm45bl set angle fail");
                    return;
                }
            }
            catch (const std::exception &e)
            {
                LERROR("Set sm45bl angle service: The angle is not number");
                _return.code = -3;
                _return.__set_data("The angle is not number");
                return;
            }
        }
        else if (request.command == "sm45bl_set_origin")
        {
            auto sm45bls = hr::device::DeviceFactory::GetSm45Bls();

            try
            {
                // 解析data参数 uint8_t id
                uint8_t id = atoi(request.data.c_str());
                auto it = sm45bls.find(id);
                if (it == sm45bls.end())
                {
                    LERROR("Set sm45bl origin service: The sm45bl is not found");
                    _return.code = -1;
                    _return.__set_data("sm45bl is not found");
                    return;
                }
                auto [valid, code] = (it->second)->SetOrigin();
                if (!valid)
                {
                    LERROR("Set sm45bl origin service: SetOrigin failed: code: {}", code);
                    _return.code = code;
                    _return.__set_data("sm45bl set origin fail");
                    return;
                }
            }
            catch (const std::exception &e)
            {
                LERROR("Set sm45bl origin service: The id is not number");
                _return.code = -3;
                _return.__set_data("The id is not number");
                return;
            }
        }
        else if (request.command == "sm45bl_enable_torque")
        {
            auto sm45bls = hr::device::DeviceFactory::GetSm45Bls();

            try
            {
                // 设置空调温度
                std::vector<std::string> results;
                // 解析data参数 uint8_t id  uint8_t value
                boost::split(results, request.data, [](char c)
                             { return c == ','; });
                if (results.size() != 2)
                {
                    LERROR("Set sm45bl enable torque service: invalid parameters");
                    // 参数错误
                    _return.code = -2;
                    _return.__set_data("invalid parameters");
                    return;
                }
                uint8_t id = atoi(results[0].c_str());
                int16_t val = atoi(results[1].c_str());

                auto it = sm45bls.find(id);
                if (it == sm45bls.end())
                {
                    LERROR("Set sm45bl enable torque service: The sm45bl is not found");
                    _return.code = -1;
                    _return.__set_data("sm45bl is not found");
                    return;
                }
                auto [valid, code] = (it->second)->EnableTorque(val);
                if (!valid)
                {
                    LERROR("Set sm45bl enable torque service: RunToAngle failed: code: {}", code);
                    _return.code = code;
                    _return.__set_data("sm45bl set enable torque fail");
                    return;
                }
            }
            catch (const std::exception &e)
            {
                LERROR("Set sm45bl enable torque service: The angle is not number");
                _return.code = -3;
                _return.__set_data("The enable torque is not number");
                return;
            }
        }
        // else if (request.command == "query_hand_to_origin_method")
        // {
        //     try
        //     {
        //         std::string result{};
        //         uint32_t retry_count = 5;
        //         auto r = hr::action::ActionSetPos::ArmToOriginCheck(result);
        //         for (uint32_t retry_num = 0; retry_num <= retry_count; ++retry_num)
        //         {
        //             if (r.first == 0)
        //             {
        //                 break; // 成功则退出循环
        //             }
        //             if (retry_num < retry_count)
        //             {
        //                 std::this_thread::sleep_for(std::chrono::milliseconds(20));
        //                 r = hr::action::ActionSetPos::ArmToOriginCheck(result);
        //                 // 继续
        //                 continue;
        //             }
        //             // 达到重试次数限制后退出循环
        //             break;
        //         }
        //         LINFO("FUN:{} LINE:{} ArmToOriginCheck result:{}", __FUNCTION__, __LINE__, result);
        //         _return.code = r.first;
        //         // 获取当前时间戳
        //         _return.__set_data(result);
        //     }
        //     catch (const std::exception &e)
        //     {
        //         _return.code = -7;
        //         _return.__set_data("query hand to origin method failed");
        //     }
        //     return;
        // }
        else if (request.command == "set_battery_storage_cycle")
        {

            auto bat_groups = hr::device::DeviceFactory::GetBatteryCabin()->GetBatterGroups();

            try
            {
                // // 打开文件一个文件
                // std::ofstream ofs;
                // ofs.exceptions(std::ofstream::failbit | std::ofstream::badbit);
                // try
                // {
                //     ofs.open("/tmp/bat_store.txt");
                //     ofs << request.data << std::endl;
                // }
                // catch (const std::ios_base::failure &e)
                // {
                //     exit(1);
                // }

                int16_t val = atoi(request.data.c_str());
                // ofs << "val :" << val << std::endl;
                std::pair<bool, int16_t> result{true, 0};
                for (auto [k, grp] : bat_groups)
                {
                    auto res = grp->WriteStorageCycle(val);
                    if (!res.first)
                    {
                        result = res;
                    }
                }

                if (!result.first)
                {
                    LERROR("Set set_battery_storage_cycle code = {} ", result.second);
                    _return.code = result.second;
                    _return.__set_data("Set set_battery_storage_cycle failed");
                    return;
                }
                else
                {
                    _return.code = 0;
                    _return.__set_data("set_battery_storage_cycle success");
                    return;
                }
            }
            catch (const std::exception &e)
            {
                LERROR("Set set_battery_storage_cycle service: The value is not number");
                _return.code = -3;
                _return.__set_data("The storage_cycle is not number");
                return;
            }
        }
        else
        {
            LERROR("Rpc service DeviceControl error: unkown command");
            // 未知命令
            _return.code = -4;
            _return.__set_data("unknow command");
        }
    }

    void ServoControl(ServoControlResponse &_return, const ServoControlRequest &request)
    {
        LERROR("Rpc service ServoControl request command:{} data:{} servo_id:{}", request.command, request.data,
               request.servo_id);
        std::shared_ptr<hr::device::Servo> servo;
        try
        {
            servo = hr::device::DeviceFactory::GetServo(request.servo_id);
        }
        catch (const std::exception &e)
        {
            LERROR("Rpc service ServoControl error:{}", e.what());
            _return.code = 2;
            _return.__set_data("servo not found");
            return;
        }
        if (request.command == "run_to_position")
        {
            std::vector<std::string> results;

            boost::split(results, request.data, [](char c)
                         { return c == ','; });
            if (results.size() != 4)
            {
                LERROR("Rpc service ServoControl invalid parameters");
                // 参数错误
                _return.code = 1;
                _return.__set_data("invalid parameters");
                return;
            }
            try
            {
                // 绝对位置 1
                if (results[0] == "1")
                {
                    auto [valid, code] = servo->RunToPosition(std::atoi(results[1].c_str()),
                                                              std::atoi(results[2].c_str()),
                                                              std::atoi(results[3].c_str()));
                    if (!valid)
                    {
                        LERROR("Rpc service ServoControl run to position failed");
                        _return.code = code;
                        _return.__set_data("run to position failed");
                        return;
                    }
                    _return.code = 0;
                    _return.__set_data("run to position success");
                    return;
                }
                // 相对位置
                int32_t position;
                {
                    auto [valid, code] = servo->GetRealtimePosition(position);
                    if (!valid)
                    {
                        LERROR("Rpc service ServoControl get realtime position failed");
                        _return.code = code;
                        _return.__set_data("get realtime position failed");
                        return;
                    }
                }
                auto [valid, code] = servo->RunToPosition(std::atoi(results[1].c_str()) + position,
                                                          std::atoi(results[2].c_str()), std::atoi(results[3].c_str()));
                if (!valid)
                {
                    LERROR("Rpc service ServoControl run to position failed");
                    _return.code = code;
                    _return.__set_data("run to position failed");
                    return;
                }
                _return.code = 0;
                _return.__set_data("run to position success");
            }
            catch (const std::exception &e)
            {
                LERROR("Rpc service ServoControl error:{}", e.what());
            }
        }

        if (request.command == "run_to_torque")
        {
            auto [valid, code] = servo->RunTorque(std::atoi(request.data.c_str()));
            if (!valid)
            {
                LERROR("Rpc service ServoControl set torque failed");
                _return.code = code;
                _return.__set_data("set torque failed");
            }
            _return.code = 0;
            _return.__set_data("set torque success");
            return;
        }

        // 设定原点
        if (request.command == "set_zero_position")
        {
            auto [valid, code] = servo->SetZeroPosition(6); // 6是以当前位置为原点
            if (!valid)
            {
                LERROR("Rpc service ServoControl set_zero_position failed");
                _return.code = code;
                _return.__set_data("set_zero_position failed");
            }
            _return.code = 0;
            _return.__set_data("set_zero_position success");
            return;
        }

        if (request.command == "stop")
        {
            auto [valid, code] = servo->Stop();
            if (!valid)
            {
                LERROR("Rpc service ServoControl stop failed");
                _return.code = code;
                _return.__set_data("stop failed");
                return;
            }
            _return.code = 0;
            _return.__set_data("stop success");
            return;
        }
    }

    void ControlBoard(ControlBoardResponse &_return, const ControlBoardRequest &request)
    {
        try
        {
            auto control_board = hr::device::DeviceFactory::GetControlBoard();
            if (request.command == "enable")
            {
                auto [valid, code] = control_board->SetDO(std::atoi(request.data.c_str()), true);
                if (!valid)
                {
                    LERROR("Rpc service ControlBoard enable failed");
                    _return.code = code;
                    _return.__set_data("enable failed");
                    return;
                }
                _return.code = 0;
                _return.__set_data("enable success");
                return;
            }

            if (request.command == "disable")
            {
                auto [valid, code] = control_board->SetDO(std::atoi(request.data.c_str()), false);
                if (!valid)
                {
                    LERROR("Rpc service ControlBoard disable failed");
                    _return.code = code;
                    _return.__set_data("disable failed");
                    return;
                }
                _return.code = 0;
                _return.__set_data("disable success");
            }
        }
        catch (const std::exception &e)
        {
            LERROR("Rpc service ControlBoard error:{}", e.what());
            _return.code = 1;
            _return.__set_data("error");
        }
    }
};

namespace hr::thread
{
    int CommandTask(std::string &bind_address, int context_num)
    {
        zmq::context_t pub_context(5);
        zmq::socket_t publisher(pub_context, ZMQ_PUB);
        publisher.bind(bind_address);
        LDEBUG("Zmq publisher started on {}", bind_address);

        auto state = hr::store::StoreFactory::GetState();
        while (true)
        {
            try
            {
                auto report_data = state->GetReportData();
                std::string data_string;
                if (report_data->SerializeToString(&data_string))
                {
                    zmq::message_t message(data_string);
                    publisher.send(message, zmq::send_flags::none);
                }

                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
            catch (const std::exception &e)
            {
                LERROR("Zmq publisher error: {}", e.what());
            }
        }
        return 0;
    }

    int CommandService(std::string &address, int port)
    {
        using namespace apache::thrift;
        using namespace apache::thrift::protocol;
        using namespace apache::thrift::transport;
        using namespace apache::thrift::server;
        while (true)
        {
            try
            {
                auto handler = std::make_shared<ServiceHandler>();
                auto processor = std::make_shared<ServiceProcessor>(handler);
                LERROR("Rpc service CommandService OK");
                LERROR("Rpc service CommandService address {} port {}", address, port);
                auto transport = std::make_shared<TServerSocket>(address, port);
                auto transportFactory = std::make_shared<TBufferedTransportFactory>();
                auto protocolFactory = std::make_shared<TBinaryProtocolFactory>();

                auto threadManager = ThreadManager::newSimpleThreadManager(100);
                auto threadFactory = std::make_shared<ThreadFactory>();
                threadManager->threadFactory(threadFactory);
                threadManager->start();
                LERROR("Rpc service CommandService OK2")
                TThreadPoolServer server(
                    processor,
                    transport,
                    transportFactory,
                    protocolFactory,
                    threadManager);
                server.serve();
            }
            catch (const std::exception &e)
            {
                LERROR("Rpc service CommandService error")
            }
        }
    }
}