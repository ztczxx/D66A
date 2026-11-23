#include "hr_sm45bl_monitor_thread.hpp"
#include "hr_device.hpp"
#include <iostream>
#include <thread>
#include "hr_store.hpp"
#include <unordered_map>
#include "hr_logger.hpp"
#include "hr_cache.hpp"
namespace hr::thread
{

    int SerialModbusSm45blMonitor(const std::string &serial_name)
    {

        auto cache = hr::store::StoreFactory::GetCache();
        const uint8_t retry_count = 1;
        const long long expire_ms = 5000;
        uint64_t sleep_ms = 300;
        int res;

        // 　获得所有串口的SM45BL
        auto &sm45bls = hr::device::DeviceFactory::GetSm45Bls();
        // 找到当前串口的SM45BL
        std::unordered_map<uint16_t, std::shared_ptr<hr::device::ModbusRtuSM45BL>> sm45bl_map;
        for (auto [id, sm45bl] : sm45bls)
        {
            if (sm45bl->GetConfig()->port_name == serial_name && sm45bl->GetConfig()->port_type == "Serial")
            {
                sm45bl_map.emplace(sm45bl->GetConfig()->id, sm45bl);
            }
        }

        while (true)
        {

            if (sm45bl_map.empty())
            {
                LERROR("No sm45bl found on " + serial_name);
                return -1;
            }

            for (auto &[id, sm45bl] : sm45bl_map)
            {

                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                hr::device::ModbusRtuSM45BL::Status status;
                hr::store::Cache::Sm45blStatus cache_status;

                auto [success, ret] = sm45bl->GetStatus(status);
                if (!success)
                {
                    LERROR("Get sm45bl status failed, id: " + std::to_string(id));
                    continue;
                }
                // 存储到缓存
                cache_status.id = id;
                cache_status.status = status.status;
                cache_status.angle = status.angle;
                cache_status.ts = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
                cache->SetSm45blStatus(cache_status, expire_ms);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
}
