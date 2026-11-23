#include "hr_sensor_monitor_thread.hpp"
#include "hr_device.hpp"
#include <thread>
#include "hr_logger.hpp"
#include "hr_store.hpp"


namespace hr::thread
{

    int ReadTemperatureHumidity(const std::unordered_map<std::string, std::shared_ptr<hr::device::TemperatureHumidity>> &temperature_humidities)
    {
        uint8_t retry_count = 2;
        uint8_t retry_num = 0;
        std::unordered_map<int16_t, hr::store::Cache::TemperatureHumidityStatus> temperature_humiditie_status;
        for (auto &[name, dev] : temperature_humidities)
        {
            retry_num = 0;
            for (;;)
            {

                hr::device::TemperatureHumidity::DataResult data = {};
                std::pair<bool, int> res = dev->GetTemperatureAndHumidity(data);
                if (!res.first)
                {
                    if (retry_num++ < retry_count)
                    {
                        continue;
                    }
                    LERROR("read temperature and humidity id:{} name:{} error: {}", dev->GetConfig()->id, dev->GetConfig()->name, res.second);
                }
                else
                {
                    // 读取成功
                    LINFO("read temperature and humidity success: temperature {} humidity {}", data.temperature, data.humidity);
                    hr::store::Cache::TemperatureHumidityStatus status = {
                        id : dev->GetConfig()->id,
                        name : dev->GetConfig()->name,
                        humidity : data.humidity,
                        temperature : data.temperature,
                        ts : std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count(),
                    };
                    temperature_humiditie_status.emplace(status.id, status);
                }
                break;
            }
        }
        LINFO("TemperatureHumidity count:{} save to cache", temperature_humiditie_status.size());
        int res = hr::store::StoreFactory::GetCache()->SetTemperatureHumiditys(temperature_humiditie_status, 10000);
        if (res != 0)
        {
            LERROR("WindSpeedDirection save to cache error: {}", res);
        }
        return 0;
    }

    int ReadWindSpeedDirection(const std::unordered_map<std::string, std::shared_ptr<hr::device::WindSpeedDirection>> &wind_speed_directions)
    {
        const uint8_t retry_count = 2;
        uint8_t retry_num = 0;
        std::unordered_map<int16_t, hr::store::Cache::WindStatus> wind_status = {};
        for (auto &[name, dev] : wind_speed_directions)
        {
            retry_num = 0;
            for (;;)
            {

                hr::device::WindSpeedDirection::DataResult data = {};
                std::pair<bool, int> res = dev->GetWindSpeedAndDirection(data);
                if (!res.first)
                {
                    if (retry_num++ < retry_count)
                    {
                        continue;
                    }
                    LERROR("read wind speed and direction id:{} name:{} error: {}", dev->GetConfig()->id, dev->GetConfig()->name, res.second);
                }
                else
                {
                    // 读取成功
                    LINFO("read wind speed and direction success: speed {} direction {}", data.speed, data.direction);
                    hr::store::Cache::WindStatus status = {
                        id : dev->GetConfig()->id,
                        name : dev->GetConfig()->name,
                        speed : data.speed,
                        direction : data.direction,
                        ts : std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count(),
                    };
                    wind_status.emplace(status.id, status);
                }
                break;
            }
        }
        LINFO("WindSpeedDirection count:{} save to cache", wind_status.size());
        int res = hr::store::StoreFactory::GetCache()->SetWinds(wind_status, 10000);
        if (res != 0)
        {
            LERROR("WindSpeedDirection save to cache error: {}", res);
        }

        return 0;
    }

    int SensorMonitor()
    {
        std::this_thread::sleep_for(std::chrono::seconds(2));
        // 获得温湿度传感器
        auto &temperature_humidities = hr::device::DeviceFactory::GetTemperatureHumidities();
        // // 获得风速风向传感器
        // auto &wind_speed_directions = hr::device::DeviceFactory::GetWindSpeedDirections();

        for (;;)
        {
            // 循环读取温度和湿度
            ReadTemperatureHumidity(temperature_humidities);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));

            // // 循环读取风速和风向
            // ReadWindSpeedDirection(wind_speed_directions);
            // std::this_thread::sleep_for(std::chrono::milliseconds(100));
            // std::this_thread::sleep_for(std::chrono::seconds(5));
        }
    }
}