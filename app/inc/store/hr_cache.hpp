#pragma once
#include <memory>
#include <sw/redis++/redis++.h>
#include <unordered_map>
#include <iostream>
#include <hr_battery.hpp>
#include "hr_logger.hpp"
#include "absl/strings/str_split.h"
#include "absl/strings/str_join.h"
#include <string>
#include <fstream>
namespace hr::store
{
    using namespace sw::redis;
    class Cache
    {
    public:
        struct Config
        {
            std::string host;
            int port;
            std::string password;
            int db;
            int64_t socket_timeout_ms;
            std::size_t pool_size;
            int64_t pool_wait_timeout_ms;
            int64_t pool_connection_lifetime_sec;
        };

        struct ServoStatus
        {
            int16_t servo_id;
            int16_t speed;
            int32_t position;
            uint16_t fault_code;
            int16_t torque;
            uint16_t di;
            int64_t ts;
        };

        struct AirConditioningStatus
        {
            // name
            std::string name;
            // 柜温
            int16_t cabinet_temperature = 0;
            // 零度
            int16_t freezing_point = 0;
            // 湿度
            int16_t humidity = 0;
            // 目标温度
            int16_t target_temperature = 0;
            // 制冷上下限
            uint16_t cooling_down_limit = 0;
            uint16_t cooling_up_limit = 0;
            // 制热上下限
            uint16_t heating_down_limit = 0;
            uint16_t heating_up_limit = 0;
            int64_t ts;
        };

        struct AirTemperatureSetting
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
                                          // 柜温
            int16_t cabinet_temperature = 0;
            // 零度
            int16_t freezing_point = 0;
            // 湿度
            int16_t humidity = 0;

            // name
            std::string name;
            int64_t ts;
        };

        // 温湿度状态
        struct TemperatureHumidityStatus
        {
            uint16_t id;
            std::string name;
            int16_t humidity;
            int16_t temperature;
            int64_t ts;
        };

        // 风速风向状态
        struct WindStatus
        {
            uint16_t id;
            std::string name;
            int16_t speed;
            int16_t direction;
            int64_t ts;
        };

        struct BatteryStatus
        {
            int id;
            std::string name;
            bool valid;
            std::vector<std::string> owners; ///< 电池拥有者
            uint16_t level;                  ///< 电量百分比
            int16_t temperature;             ///< 温度值 电池后一位小数　　-500 - 1000
            int16_t current;                 ///< 充电电流值 ma
            uint16_t voltage;                ///< 电压值 mv
            uint16_t status_code;            ///< 状态码
            int16_t storage_cycle;          ///< 存储周期
            int64_t ts;
        };

        struct Sm45blStatus
        {
            int id;
            uint8_t status;
            float angle;
            int64_t ts;
        };

        struct AirConditioningSystemInfo
        {
            // 相对地址：0x0000 (DEC: 0)
            // 访问类型：只读整型量 (16 bits)
            // 备注：0：空闲, 1：准备启动, 2：运行, 3：延时停机, 4：停整机故障
            unsigned short run_status; // 机组运行状态

            // 相对地址：0x0001 (DEC: 1)
            // 访问类型：只读整型量 (16 bits)
            // 备注：按位定义 (B0=压机过载, B1=压机高压, B3=烟感传感器, B4=水浸传感器, B5=门禁开关)
            unsigned short input_status1; // 开关量输入状态1

            // 相对地址：0x0002 (DEC: 2)
            // 访问类型：只读整型量 (16 bits)
            // 备注：按位定义 (B0=压机/外风机, B1=内风机, B2=电加热, B3=报警, B4=排氢风机/应急风机)
            unsigned short relay_status; // 继电器状态

            // 相对地址：0x0003 (DEC: 3)
            // 访问类型：只读整型量 (16 bits)
            // 备注：按位定义 (B0=柜内温度探头故障, B1=柜内高温告警, B10=柜内低温告警)
            unsigned short fault_info1; // 故障信息1

            // 相对地址：0x0004 (DEC: 4)
            // 访问类型：只读整型量 (16 bits)
            // 备注：按位定义 (B0=冷凝温度过高, B1=压缩机电流过高, B4=压缩机高压, B8=门禁开关报警)
            unsigned short fault_info2; // 故障信息2

            // 相对地址：0x0005 (DEC: 5)
            // 访问类型：只读整型量 (16 bits)
            unsigned short reserved1; // 备用

            // 相对地址：0x0006 (DEC: 6)
            // 访问类型：只读整型量 (16 bits)
            // 备注：单位 0.1℃
            int16_t cabinet_temp; // 柜内温度

            // 相对地址：0x0007 (DEC: 7)
            // 访问类型：只读整型量 (16 bits)
            // 备注：单位 0.1℃
            int16_t evaporation_temp; // 蒸发温度

            // 相对地址：0x0008 (DEC: 8)
            // 访问类型：只读整型量 (16 bits)
            // 备注：单位 0.1℃
            int16_t ambient_temp; // 环境温度

            // 相对地址：0x0009 (DEC: 9)
            // 访问类型：只读整型量 (16 bits)
            // 备注：单位 0.1℃
            int16_t exhaust_temp; // 排气温度

            // 相对地址：0x000A (DEC: 10)
            // 访问类型：只读整型量 (16 bits)
            // 备注：单位 0.1℃
            int16_t condensing_temp; // 冷凝温度

            // 相对地址：0x000B (DEC: 11)
            // 访问类型：只读整型量 (16 bits)
            // 备注：单位 0.1%RH
            int16_t return_humidity; // 回风湿度(温湿度传感器)

            // 相对地址：0x000C (DEC: 12)
            // 访问类型：只读整型量 (16 bits)
            // 备注：单位 0.1℃
            int16_t return_temp; // 回风温度(温湿度传感器)
            int16_t target_temp; // 目标温度
            std::string name;
            int64_t ts;
        };

    private:
        std::shared_ptr<Config>
            _config_ptr;
        std::shared_ptr<sw::redis::Redis> _redis_ptr;

    public:
        Cache(Config &config) : _config_ptr(std::make_shared<Config>(config))
        {
            ConnectionOptions connection_options;
            connection_options.host = config.host;
            connection_options.port = config.port;
            connection_options.password = config.password;
            connection_options.db = config.db;
            connection_options.socket_timeout = std::chrono::milliseconds(config.socket_timeout_ms);
            ConnectionPoolOptions pool_options;
            pool_options.size = config.pool_size; // Pool size, i.e. max number of connections.
            // Optional. Max time to wait for a connection. 0ms by default, which means wait forever.
            // Say, the pool size is 3, while 4 threds try to fetch the connection, one of them will be blocked.
            pool_options.wait_timeout = std::chrono::milliseconds(config.pool_wait_timeout_ms);
            // Optional. Max lifetime of a connection. 0ms by default, which means never expire the connection.
            // If the connection has been created for a long time, i.e. more than `connection_lifetime`,
            // it will be expired and reconnected.
            pool_options.connection_lifetime = std::chrono::seconds(config.pool_connection_lifetime_sec);

            _redis_ptr = std::make_shared<sw::redis::Redis>(connection_options, pool_options);
        }

        std::pair<std::shared_ptr<std::string>, int> Get(const std::string &key)
        {

            try
            {
                auto val = _redis_ptr->get(key); // 返回的是 OptionalString
                if (val)
                { // 检查是否有值
                    return std::make_pair(std::make_shared<std::string>(*val), 0);
                }
                else
                {
                    return std::make_pair(nullptr, 0); // 或抛出异常 throw std::runtime_error("Key not found");
                }
            }
            catch (const ReplyError &err)
            {
                return std::make_pair(nullptr, -1);
            }
            catch (const TimeoutError &err)
            {
                return std::make_pair(nullptr, -2);
            }
            catch (const ClosedError &err)
            {
                return std::make_pair(nullptr, -3);
            }
            catch (const IoError &err)
            {
                return std::make_pair(nullptr, -4);
            }
            catch (const Error &err)
            {
                return std::make_pair(nullptr, -5);
            }
            return std::make_pair(nullptr, -6);
        }

        int Set(const std::string &key, const std::string &value, int64_t ms)
        {

            try
            {
                // 使用 transaction()
                auto tx = _redis_ptr->transaction();
                tx.set(key, value);
                tx.pexpire(key, ms);
                tx.exec();
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
        }

        int SetServo(const ServoStatus &servo_status, int64_t ms)
        {
            try
            {
                // 使用 transaction()
                auto tx = _redis_ptr->transaction();
                std::string key = "servo:" + std::to_string(servo_status.servo_id);
                tx.hset(key, "servo_id", std::to_string(servo_status.servo_id));
                tx.hset(key, "speed", std::to_string(servo_status.speed));
                tx.hset(key, "position", std::to_string(servo_status.position));
                tx.hset(key, "torque", std::to_string(servo_status.torque));
                tx.hset(key, "di", std::to_string(servo_status.di));
                tx.hset(key, "fault_code", std::to_string(servo_status.fault_code));
                tx.hset(key, "ts", std::to_string(servo_status.ts));
                // tx.hmset("servo:" + std::to_string(servo_id), attrs.begin(), attrs.end());
                tx.pexpire(key, ms);
                // exec() 会返回 QueuedReplies 对象，如果任何命令失败会抛出异常
                tx.exec();
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            return 0;
        }

        int SetDigitalInput(std::vector<bool> &di_values, int64_t ms)
        {
            try
            {
                std::string di_values_str;
                for (auto di_value : di_values)
                {
                    di_values_str += di_value ? "1" : "0";
                }
                // 使用 transaction()
                auto tx = _redis_ptr->transaction();
                tx.set("digital_input", di_values_str);
                tx.pexpire("digital_input", ms);
                tx.exec();
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            return 0;
        }

        int SetDigitalOutput(std::vector<bool> &do_values, int64_t ms)
        {
            try
            {

                std::string do_values_str;
                for (auto do_value : do_values)
                {
                    do_values_str += do_value ? "1" : "0";
                }

                // 使用 transaction()
                auto tx = _redis_ptr->transaction();
                tx.set("digital_output", do_values_str);
                tx.pexpire("digital_output", ms);
                tx.exec();
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            return 0;
        }

        int SetBatteries(const std::unordered_map<uint16_t, hr::device::Battery> &batteries, int64_t ms)
        {
            try
            {
                auto tx = _redis_ptr->transaction();
                for (const auto &[battery_id, battery] : batteries)
                {
                    std::string battery_key = "battery:" + std::to_string(battery_id);

                    std::unordered_map<std::string, std::string> attrs = {
                        {"id", std::to_string(battery_id)},
                        {"name", battery.name},
                        {"valid", std::to_string(battery.valid)},
                        {"owners", absl::StrJoin(battery.owners, ",")},
                        {"level", std::to_string(battery.level)},
                        {"temperature", std::to_string(battery.temperature)},
                        {"current", std::to_string(battery.current)},
                        {"voltage", std::to_string(battery.voltage)},
                        {"status_code", std::to_string(battery.status_code)},
                        {"storage_cycle", std::to_string(battery.storage_cycle)},
                        {"ts", std::to_string(battery.ts)},
                    };
                    tx.hmset(battery_key, attrs.begin(), attrs.end());
                    tx.pexpire(battery_key, ms);
                }
                tx.exec();
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
        }

        int SetWinds(std::unordered_map<int16_t, WindStatus> &wind_statuses, int64_t ms)
        {
            try
            {
                auto tx = _redis_ptr->transaction();
                for (const auto &[id, status] : wind_statuses)
                {
                    std::string key = "wind:" + std::to_string(id);
                    std::unordered_map<std::string, std::string> attrs = {
                        {"id", std::to_string(id)},
                        {"name", status.name},
                        {"speed", std::to_string(status.speed)},
                        {"direction", std::to_string(status.direction)},
                        {"ts", std::to_string(status.ts)},
                    };
                    tx.hmset(key, attrs.begin(), attrs.end());
                    tx.pexpire(key, ms);
                }
                tx.exec();
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
        }

        int SetTemperatureHumiditys(std::unordered_map<int16_t, TemperatureHumidityStatus> &temperature_humidity_statuses, int64_t ms)
        {
            try
            {
                auto tx = _redis_ptr->transaction();
                for (const auto &[id, status] : temperature_humidity_statuses)
                {
                    std::string key = "temperature_humidity:" + std::to_string(id);
                    std::unordered_map<std::string, std::string> attrs = {
                        {"id", std::to_string(id)},
                        {"name", status.name},
                        {"temperature", std::to_string(status.temperature)},
                        {"humidity", std::to_string(status.humidity)},
                        {"ts", std::to_string(status.ts)},
                    };
                    tx.hmset(key, attrs.begin(), attrs.end());
                    tx.pexpire(key, ms);
                }
                tx.exec();
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                LINFO("FUN:{} LINE:{} RETURN:-1", __FUNCTION__, __LINE__);
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
        }

        int GetServos(std::vector<ServoStatus> &servo_statuses)
        {
            try
            {
                // 使用SCAN命令获取所有servo键
                std::vector<std::string> servo_keys;
                sw::redis::Cursor cursor = 0;
                do
                {
                    cursor = _redis_ptr->scan(cursor, "servo:*", std::inserter(servo_keys, servo_keys.end()));
                } while (cursor != 0);

                if (servo_keys.empty())
                {
                    return 0; // 没有找到任何servo键
                }

                // 使用事务获取所有键的哈希值
                auto tx = _redis_ptr->transaction();

                // 为每个键添加HGETALL命令
                for (const auto &key : servo_keys)
                {
                    tx.hgetall(key);
                }

                // 执行事务并获取结果
                auto replies = tx.exec();

                // 处理结果
                for (size_t i = 0; i < servo_keys.size(); ++i)
                {
                    const auto &key = servo_keys[i];
                    std::unordered_map<std::string, std::string> hash_values;
                    // 获取第i个命令的结果（HGETALL的结果）
                    replies.get(i, std::inserter(hash_values, hash_values.end()));

                    ServoStatus status;
                    // 从哈希值中提取其他信息
                    status.servo_id = static_cast<int16_t>(std::stoi(hash_values["servo_id"]));
                    status.speed = static_cast<int16_t>(std::stoi(hash_values["speed"]));
                    status.position = std::stoi(hash_values["position"]);
                    status.torque = static_cast<int16_t>(std::stoi(hash_values["torque"]));
                    status.di = static_cast<uint16_t>(std::stoi(hash_values["di"]));
                    status.fault_code = static_cast<uint16_t>(std::stoi(hash_values["fault_code"]));
                    status.ts = std::stoll(hash_values["ts"]);
                    // 将结果添加到向量中
                    servo_statuses.push_back(status);
                }

                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            catch (const std::exception &err)
            {
                LERROR("GetServos error : {}", err.what());
                return -6;
            }
        }

        int GetBatteries(std::vector<BatteryStatus> &battery_statuses)
        {
            try
            {
                // 使用SCAN命令获取所有servo键
                std::vector<std::string> battery_keys;
                sw::redis::Cursor cursor = 0;
                do
                {
                    cursor = _redis_ptr->scan(cursor, "battery:*", std::inserter(battery_keys, battery_keys.end()));
                } while (cursor != 0);

                if (battery_keys.empty())
                {
                    return 0; // 没有找到任何servo键
                }

                // 使用事务获取所有键的哈希值
                auto tx = _redis_ptr->transaction();

                // 为每个键添加HGETALL命令
                for (const auto &key : battery_keys)
                {
                    tx.hgetall(key);
                }

                // 执行事务并获取结果
                auto replies = tx.exec();

                // 处理结果
                for (size_t i = 0; i < battery_keys.size(); ++i)
                {
                    const auto &key = battery_keys[i];
                    std::unordered_map<std::string, std::string> hash_values;
                    // 获取第i个命令的结果（HGETALL的结果）
                    replies.get(i, std::inserter(hash_values, hash_values.end()));

                    BatteryStatus status;

                    // 从哈希值中提取其他信息
                    status.id = std::stoi(hash_values["id"]);
                    status.name = hash_values["name"];
                    status.valid = hash_values["valid"] == "1";
                    status.owners = absl::StrSplit(hash_values["owners"], ',');
                    status.level = std::stoi(hash_values["level"]);
                    status.temperature = std::stoi(hash_values["temperature"]);
                    status.current = std::stoi(hash_values["current"]);
                    status.voltage = std::stoi(hash_values["voltage"]);
                    status.status_code = std::stoi(hash_values["status_code"]);
                    status.storage_cycle = std::stoi(hash_values["storage_cycle"]);
                    status.ts = std::stoll(hash_values["ts"]);
                    // 将结果添加到向量中
                    battery_statuses.push_back(status);
                }

                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            catch (const std::exception &err)
            {
                LERROR("GetBatteries error : {}", err.what());
                return -6;
            }
        }

        int GetWinds(std::vector<WindStatus> &wind_statuses)
        {
            try
            {
                // 使用SCAN命令获取所有键
                std::vector<std::string> keys;
                sw::redis::Cursor cursor = 0;
                do
                {
                    cursor = _redis_ptr->scan(cursor, "wind:*", std::inserter(keys, keys.end()));
                } while (cursor != 0);

                if (keys.empty())
                {
                    return 0; // 没有找到任何键
                }

                // 使用事务获取所有键的哈希值
                auto tx = _redis_ptr->transaction();

                // 为每个键添加HGETALL命令
                for (const auto &key : keys)
                {
                    tx.hgetall(key);
                }

                // 执行事务并获取结果
                auto replies = tx.exec();

                // 处理结果
                for (size_t i = 0; i < keys.size(); ++i)
                {
                    const auto &key = keys[i];
                    std::unordered_map<std::string, std::string> hash_values;
                    // 获取第i个命令的结果（HGETALL的结果）
                    replies.get(i, std::inserter(hash_values, hash_values.end()));

                    WindStatus status;
                    // 从哈希值中提取其他信息
                    status.id = std::stoi(hash_values["id"]);
                    status.speed = std::stoi(hash_values["speed"]);
                    status.direction = std::stoi(hash_values["direction"]);
                    status.name = hash_values["name"];
                    status.ts = std::stoll(hash_values["ts"]);
                    // 将结果添加到向量中
                    wind_statuses.push_back(status);
                }
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            catch (const std::exception &err)
            {
                LERROR("GetWinds error : {}", err.what());
                return -6;
            }
        }

        int GetTemperatureHumiditys(std::vector<TemperatureHumidityStatus> &temperature_humidity_statuses)
        {
            try
            {
                // 使用SCAN命令获取所有键
                std::vector<std::string> keys;
                sw::redis::Cursor cursor = 0;
                do
                {
                    cursor = _redis_ptr->scan(cursor, "temperature_humidity:*", std::inserter(keys, keys.end()));
                } while (cursor != 0);

                if (keys.empty())
                {
                    return 0; // 没有找到任何键
                }

                // 使用事务获取所有键的哈希值
                auto tx = _redis_ptr->transaction();

                // 为每个键添加HGETALL命令
                for (const auto &key : keys)
                {
                    tx.hgetall(key);
                }

                // 执行事务并获取结果
                auto replies = tx.exec();

                // 处理结果
                for (size_t i = 0; i < keys.size(); ++i)
                {
                    const auto &key = keys[i];
                    std::unordered_map<std::string, std::string> hash_values;
                    // 获取第i个命令的结果（HGETALL的结果）
                    replies.get(i, std::inserter(hash_values, hash_values.end()));

                    TemperatureHumidityStatus status;
                    // 从哈希值中提取其他信息
                    status.id = std::stoi(hash_values["id"]);
                    status.temperature = std::stoi(hash_values["temperature"]);
                    status.humidity = std::stoi(hash_values["humidity"]);
                    status.name = hash_values["name"];
                    status.ts = std::stoll(hash_values["ts"]);
                    // 将结果添加到向量中
                    temperature_humidity_statuses.push_back(status);
                }
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            catch (const std::exception &err)
            {
                LERROR("GetWinds error : {}", err.what());
                return -6;
            }
        }

        long long SetServoWorkCount(uint16_t servo_id, bool is_success)
        {
            try
            {
                if (is_success)
                {
                    return _redis_ptr->incrby("servo_success_count:" + std::to_string(servo_id), 1);
                }
                else
                {
                    return _redis_ptr->incrby("servo_fail_count:" + std::to_string(servo_id), 1);
                }
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
        }

        // 获取失败率
        int GetServoFailRate(float &servo_fail_rate)
        {
            try
            {
                auto success_opt = _redis_ptr->get("servo_success_count");
                auto fail_opt = _redis_ptr->get("servo_fail_count");
                long long success_count = success_opt ? std::stoll(*success_opt) : 0;
                long long fail_count = fail_opt ? std::stoll(*fail_opt) : 0;
                servo_fail_rate = 0;
                if (success_count + fail_count == 0)
                {
                    return 0; // 避免除零错误
                }
                servo_fail_rate = success_count * 1.000001 / (success_count + fail_count) * 100;
                return 0;
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
        }

        // 获得伺服位置标志
        int GetServoPositions(std::unordered_map<std::string, bool> &servo_positions)
        {
            try
            {
                // 使用SCAN命令获取所有键
                std::vector<std::string> keys;
                sw::redis::Cursor cursor = 0;
                do
                {
                    cursor = _redis_ptr->scan(cursor, "servo_pos:*", std::inserter(keys, keys.end()));
                } while (cursor != 0);

                if (keys.empty())
                {
                    return 0; // 没有找到任何键
                }

                // 使用事务获取所有键的哈希值
                auto tx = _redis_ptr->transaction();

                // 为每个键添加HGETALL命令
                for (const auto &key : keys)
                {
                    tx.get(key);
                }

                // 执行事务并获取结果
                auto replies = tx.exec();

                // 处理结果
                for (size_t i = 0; i < keys.size(); ++i)
                {
                    const auto &key = keys[i];

                    auto res = replies.get(i);
                    if (res.str == nullptr)
                    {
                        continue;
                    }

                    // 将结果添加到结果中
                    servo_positions.emplace(key, std::string(res.str) == "1" ? true : false);
                }
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            catch (const std::exception &err)
            {
                LERROR("GetWinds error : {}", err.what());
                return -6;
            }
        }

        int SetSm45blStatus(const Sm45blStatus &status, int64_t ms)
        {
            try
            {
                // 使用 transaction()
                auto tx = _redis_ptr->transaction();
                std::string key = "sm45bl:" + std::to_string(status.id);
                tx.hset(key, "id", std::to_string(status.id));
                tx.hset(key, "status", std::to_string(status.status));
                tx.hset(key, "angle", std::to_string(status.angle));
                tx.hset(key, "ts", std::to_string(status.ts));
                tx.pexpire(key, ms);
                // exec() 会返回 QueuedReplies 对象，如果任何命令失败会抛出异常
                tx.exec();
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            return 0;
        }

        int GetSm45blStatus(std::vector<Sm45blStatus> &sm45bl_statuses)
        {
            try
            {
                // 使用SCAN命令获取所有sm45bl键
                std::vector<std::string> sm45bl_keys;
                sw::redis::Cursor cursor = 0;
                do
                {
                    cursor = _redis_ptr->scan(cursor, "sm45bl:*", std::inserter(sm45bl_keys, sm45bl_keys.end()));
                } while (cursor != 0);

                if (sm45bl_keys.empty())
                {
                    return 0; // 没有找到任何sm45bl键
                }

                // 使用事务获取所有键的哈希值
                auto tx = _redis_ptr->transaction();

                // 为每个键添加HGETALL命令
                for (const auto &key : sm45bl_keys)
                {
                    tx.hgetall(key);
                }

                // 执行事务并获取结果
                auto replies = tx.exec();

                // 处理结果
                for (size_t i = 0; i < sm45bl_keys.size(); ++i)
                {
                    const auto &key = sm45bl_keys[i];
                    std::unordered_map<std::string, std::string> hash_values;
                    // 获取第i个命令的结果（HGETALL的结果）
                    replies.get(i, std::inserter(hash_values, hash_values.end()));

                    Sm45blStatus status;
                    // 从哈希值中提取其他信息
                    status.id = static_cast<int16_t>(std::stoi(hash_values["id"]));
                    status.status = static_cast<uint8_t>(std::stoi(hash_values["status"]));
                    status.angle = std::stod(hash_values["angle"]);
                    status.ts = std::stoll(hash_values["ts"]);
                    // 将结果添加到向量中
                    sm45bl_statuses.push_back(status);
                }

                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            catch (const std::exception &err)
            {
                LERROR("GetSm45blStatus error : {}", err.what());
                return -6;
            }
        }

        int SetAirConditioning(const AirTemperatureSetting &temperature_setting, int64_t ms)
        {
            try
            {
                // 使用 transaction()
                auto tx = _redis_ptr->transaction();
                std::string key = "air_conditioning:" + temperature_setting.name;
                tx.hset(key, "name", temperature_setting.name);
                tx.hset(key, "TS", std::to_string(temperature_setting.TS));
                tx.hset(key, "TB", std::to_string(temperature_setting.TB));
                tx.hset(key, "T1", std::to_string(temperature_setting.T1));
                tx.hset(key, "T2", std::to_string(temperature_setting.T2));
                tx.hset(key, "TC", std::to_string(temperature_setting.TC));
                tx.hset(key, "TA", std::to_string(temperature_setting.TA));
                tx.hset(key, "DS", std::to_string(temperature_setting.DS));
                tx.hset(key, "US", std::to_string(temperature_setting.US));
                tx.hset(key, "UD", std::to_string(temperature_setting.UD));
                tx.hset(key, "T0", std::to_string(temperature_setting.T0));
                tx.hset(key, "cooling_temperature", std::to_string(temperature_setting.cooling_temperature));
                tx.hset(key, "heating_temperature", std::to_string(temperature_setting.heating_temperature));
                tx.hset(key, "cabinet_temperature", std::to_string(temperature_setting.cabinet_temperature));
                tx.hset(key, "freezing_point", std::to_string(temperature_setting.freezing_point));
                tx.hset(key, "humidity", std::to_string(temperature_setting.humidity));
                tx.hset(key, "ts", std::to_string(temperature_setting.ts));
                tx.pexpire(key, ms);
                // exec() 会返回 QueuedReplies 对象，如果任何命令失败会抛出异常
                tx.exec();
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            return 0;
        }

        int GetAirConditionings(std::vector<AirTemperatureSetting> &temperature_settings)
        {
            try
            {
                // 使用SCAN命令获取所有键
                std::vector<std::string> keys;
                sw::redis::Cursor cursor = 0;
                do
                {
                    cursor = _redis_ptr->scan(cursor, "air_conditioning:*", std::inserter(keys, keys.end()));
                } while (cursor != 0);

                if (keys.empty())
                {
                    return 0; // 没有找到任何键
                }

                // 使用事务获取所有键的哈希值
                auto tx = _redis_ptr->transaction();

                // 为每个键添加HGETALL命令
                for (const auto &key : keys)
                {
                    tx.hgetall(key);
                }

                // 执行事务并获取结果
                auto replies = tx.exec();

                // 处理结果
                for (size_t i = 0; i < keys.size(); ++i)
                {
                    const auto &key = keys[i];
                    std::unordered_map<std::string, std::string> hash_values;
                    // 获取第i个命令的结果（HGETALL的结果）
                    replies.get(i, std::inserter(hash_values, hash_values.end()));

                    AirTemperatureSetting air_tmp;
                    // 从哈希值中提取其他信息
                    air_tmp.name = hash_values["name"];
                    air_tmp.TS = std::stoi(hash_values["TS"]);
                    air_tmp.TB = std::stoi(hash_values["TB"]);
                    air_tmp.T1 = std::stoi(hash_values["T1"]);
                    air_tmp.T2 = std::stoi(hash_values["T2"]);
                    air_tmp.TC = std::stoi(hash_values["TC"]);
                    air_tmp.TA = std::stoi(hash_values["TA"]);
                    air_tmp.DS = std::stoi(hash_values["DS"]);
                    air_tmp.US = std::stoi(hash_values["US"]);
                    air_tmp.UD = std::stoi(hash_values["UD"]);
                    air_tmp.T0 = std::stoi(hash_values["T0"]);
                    air_tmp.cooling_temperature = std::stoi(hash_values["cooling_temperature"]);
                    air_tmp.heating_temperature = std::stoi(hash_values["heating_temperature"]);
                    air_tmp.cabinet_temperature = std::stoi(hash_values["cabinet_temperature"]);
                    air_tmp.freezing_point = std::stoi(hash_values["freezing_point"]);
                    air_tmp.humidity = std::stoi(hash_values["humidity"]);
                    air_tmp.ts = std::stoll(hash_values["ts"]);
                    // 将结果添加到向量中
                    temperature_settings.push_back(air_tmp);
                }
                return 0; // 操作成功
            }
            catch (const ReplyError &err)
            {
                return -1;
            }
            catch (const TimeoutError &err)
            {
                return -2;
            }
            catch (const ClosedError &err)
            {
                return -3;
            }
            catch (const IoError &err)
            {
                return -4;
            }
            catch (const Error &err)
            {
                return -5;
            }
            catch (const std::exception &err)
            {
                LERROR("GetAirConditioning error : {}", err.what());
                return -6;
            }
        }
    };
}
