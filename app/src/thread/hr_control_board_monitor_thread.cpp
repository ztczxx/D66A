#include "hr_control_board_monitor_thread.hpp"

#include <iostream>
#include "hr_device.hpp"
#include <thread>
#include "hr_store.hpp"
#include "hr_logger.hpp"
#include "hr_control_board_util.hpp"
#include <algorithm>
namespace hr::thread
{
    int ControlBoardMonitor()
    {

        std::vector<bool> di_values;
        std::vector<bool> do_values;
        int32_t distance_sensor;
        std::pair<bool, int> result;
        const uint8_t retry_count = 2;
        const long long expire_ms = 1000;
        uint64_t sleep_ms = 200;
        int ret;

        std::shared_ptr<hr::device::ControlBoard> control_board = hr::device::DeviceFactory::GetControlBoard();
        auto cache = hr::store::StoreFactory::GetCache();

        while (true)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(sleep_ms));
            LDEBUG("ControlBoard read all digital input");
            di_values.clear();
            ret = hr::device::ControlBoardUtil::ReadDI(di_values, retry_count);
            if (ret != 0)
            {
                LERROR(std::string("ReadDI failed Error:(") + modbus_strerror(result.second) + ")");
                continue;
            }

            // for (int i = 0; i < di_values.size(); i++)
            // {

            //     std::cerr << di_values[i] << " ";
            // }

            // std::cerr << std::endl;

            // di 值取返
            std::vector<bool> invert_di_values(di_values.size());
            std::transform(di_values.begin(), di_values.end(), invert_di_values.begin(), [](bool i)
                           { return !i; });

            LDEBUG("ControlBoard read all digital input save to cache");
            int res = cache->SetDigitalInput(invert_di_values, expire_ms);
            if (res < 0)
            {
                LERROR("ControlBoard read all digital input save to cache failed Error:(" + std::to_string(res) + ")");
                continue;
            }
            LDEBUG("ControlBoard read all digital output");
            ret = hr::device::ControlBoardUtil::ReadDO(do_values, retry_count);
            if (ret != 0)
            {
                LERROR(std::string("ReadDO failed Error:(") + modbus_strerror(result.second) + ")");
                continue;
            }
            LDEBUG("ControlBoard read all digital output save to cache");
            res = cache->SetDigitalOutput(do_values, expire_ms);
            if (res < 0)
            {
                LERROR("ControlBoard read all digital output save to cache failed Error:(" + std::to_string(res) + ")");
                continue;
            }
            LDEBUG("ControlBoard read DistanceSensor");
            res = hr::device::ControlBoardUtil::ReadInput("DistanceSensor", distance_sensor, retry_count);
            if (res != 0)
            {
                LERROR(std::string("ReadInput(DistanceSensor) failed Error:(") + modbus_strerror(result.second) + ")");
                continue;
            }
            std::string s = std::to_string(distance_sensor);
            LDEBUG("ControlBoard read DistanceSensor save to cache");
            res = cache->Set("distance_sensor", std::to_string(distance_sensor), expire_ms);
            if (res < 0)
            {
                LERROR("ControlBoard read DistanceSensor save to cache failed Error:(" + std::to_string(res) + ")");
                continue;
            }

            LDEBUG("ControlBoard read DistanceSensor2");
            res = hr::device::ControlBoardUtil::ReadInput("DistanceSensor2", distance_sensor, retry_count);
            if (res != 0)
            {
                LERROR(std::string("ReadInput(DistanceSensor2) failed Error:(") + modbus_strerror(result.second) + ")");
                continue;
            }
            s = std::to_string(distance_sensor);
            LDEBUG("ControlBoard read DistanceSensor2 save to cache");
            res = cache->Set("distance_sensor2", std::to_string(distance_sensor), expire_ms);
            if (res < 0)
            {
                LERROR("ControlBoard read DistanceSensor2 save to cache failed Error:(" + std::to_string(res) + ")");
                continue;
            }
        }
        return 0;
    }

}