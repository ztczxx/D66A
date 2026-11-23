#include "hr_battery_cabin_monitor_thread.hpp"
#include <iostream>
#include <thread>
#include "hr_store.hpp"
#include "hr_logger.hpp"

namespace hr::thread
{
    // 电池舱监控线程
    int BatteryCabinMonitor(std::shared_ptr<hr::device::BatteryCabin> battery_cabin)
    {
        int32_t position;
        std::pair<bool, int> result;
        std::unordered_map<uint16_t, hr::device::Battery> batteries;
        const uint8_t retry_count = 2;
        const long long expire_ms = 2000;
        uint8_t retry_num = 0;
        uint64_t sleep_ms = 500;
        while (true)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
            LDEBUG("ReadBatteries ");
            retry_num = 0;
        // RETRY:
            result = battery_cabin->ReadBatteries(batteries, true);
            // if (!result.first)
            // {
            //     if (retry_num++ < retry_count)
            //     {
            //         usleep(1000 * 20);
            //         goto RETRY;
            //     }
            //     LERROR(std::string("ReadBatteries failed Error:(") + modbus_strerror(result.second) + ")");
            //     continue;
            // }

            auto cache = hr::store::StoreFactory::GetCache();
            LDEBUG("ReadBatteries save to cache");
            int res = cache->SetBatteries(batteries, expire_ms);
            if (res < 0)
            {
                LERROR("ReadBatteries save to cache failed Error:(" + std::to_string(res) + ")");
                continue;
            }
        }
    }
}