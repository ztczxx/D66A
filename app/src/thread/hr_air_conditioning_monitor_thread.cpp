#include "hr_air_conditioning_monitor_thread.hpp"
#include <iostream>
#include <thread>
#include <unordered_map>
#include "hr_device.hpp"
#include "hr_store.hpp"
namespace hr::thread
{

    int AirConditioningMonitor()
    {

        int retry_count = 0;
        std::unordered_map<std::string, std::shared_ptr<hr::device::AirConditioning>> &air_conditionings = hr::device::DeviceFactory::GetAirConditionings();
        auto cache = hr::store::StoreFactory::GetCache();
        while (true)
        {

            usleep(100 * 1000);
            for (auto &[name, air_conditioning] : air_conditionings)
            {

                retry_count = 0;
                hr::device::AirConditioning::Status status; // 空调状态
            RETRY_STATUS:
                auto result = air_conditioning->ReadStatus(status);
                if (!result.first)
                {
                    if (retry_count++ < 5)
                    {
                        usleep(50 * 1000);
                        goto RETRY_STATUS;
                    }
                    continue;
                }
                retry_count = 0;
            RETRY_SETTING:
                hr::store::Cache::AirTemperatureSetting air_temperature_setting;
                hr::device::AirConditioning::TemperatureSetting temperature_setting;
                result = air_conditioning->ReadTemperatureSetting(temperature_setting);
                if (!result.first)
                {
                    if (retry_count++ < 5)
                    {
                        usleep(50 * 1000);
                        goto RETRY_SETTING;
                    }
                    continue;
                }
                air_temperature_setting.name = name;
                air_temperature_setting.TS = temperature_setting.TS;
                air_temperature_setting.TB = temperature_setting.TB;
                air_temperature_setting.T1 = temperature_setting.T1;
                air_temperature_setting.T2 = temperature_setting.T2;
                air_temperature_setting.TC = temperature_setting.TC;
                air_temperature_setting.TA = temperature_setting.TA;
                air_temperature_setting.DS = temperature_setting.DS;
                air_temperature_setting.US = temperature_setting.US;
                air_temperature_setting.UD = temperature_setting.UD;
                air_temperature_setting.cooling_temperature = temperature_setting.TS / 10;
                air_temperature_setting.heating_temperature = (temperature_setting.US);
                air_temperature_setting.cabinet_temperature = status.cabinet_temperature / 10;
                air_temperature_setting.freezing_point = status.freezing_point;
                air_temperature_setting.humidity = 0;
                air_temperature_setting.ts = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();

                // // 读取报警信息
                // result = air_conditioning->ReadAlarm(alarm);
                cache->SetAirConditioning(air_temperature_setting, 10000);
            }

            sleep(2);

            // std::this_thread::sleep_for(std::chrono::milliseconds(500));
            // result = air_conditioning->ReadTargetTemperature(temperature);
            // if (!result.first)
            // {
            //     continue;
            // }
        }
    }

}