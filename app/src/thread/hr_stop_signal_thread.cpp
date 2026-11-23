#include "hr_stop_signal_thread.hpp"
#include "unistd.h"
#include <iostream>
#include "hr_device.hpp"
#include <thread>
#include "hr_store.hpp"
#include "hr_cache.hpp"
#include <future>
#include "hr_error.hpp"
#include "hr_servo_util.hpp"
namespace hr::thread
{

    int StopSerialModbusServo(std::string serial_name)
    {
        const uint8_t retry_count = 4;
        LINFO("STOP SERVO");
        // 　获得所有伺服
        auto &servos = hr::device::DeviceFactory::GetServos();
        // 找到当前串口的伺服
        std::unordered_map<uint16_t, std::shared_ptr<hr::device::Servo>> servo_map;
        for (auto &[k, s] : servos)
        {
            if (s->GetPortName() == serial_name && s->GetPortType() == "Serial")
            {
                servo_map.emplace(s->GetServoId(), s);
            }
        }
        // 为空,他下边没有 伺服电机
        if (servo_map.empty())
        {
            return 0;
        }

        std::vector<std::future<int>> futures; // 异步停止伺服
        for (auto &[id, servo] : servo_map)
        {
            futures.push_back(std::async(std::launch::async, [id, servo]()
                                         { return hr::device::ServoUtil::ServoDisable(id, retry_count); }));
        }

        int err = 0;
        for (auto &f : futures)
        {
            int res = f.get();
            if (res != 0)
            {
                err = res;
                LERROR("StopSerialModbusServo Error: {} ", modbus_strerror(res));
            }
        }

        return err;
    }
    int StopSignalThread()
    {

        // 停止夹爪
        auto state = hr::store::StoreFactory::GetState();
        for (;;)
        {
            LINFO("WaitStopSignal");
            state->WaitStopSignal();  // 等待停止信号
            state->ResetSignal();     // 清除停止信号值
            LINFO("停止信号处理中");
            // std::vector<hr::config::Serial> modbus_serials;
            std::vector<std::future<int>> futures;
            auto serials = hr::config::ConfigFactory::GetSerials(); // 串口 modbus 伺服监控
            for (auto [k, s] : serials)
            {
                if (!s.IsModbus())
                {
                    continue;
                }
                futures.push_back(std::async(std::launch::async, StopSerialModbusServo, s.Name()));
            }

            for (auto &f : futures)
            {
                int res = f.get();
                if (res != 0)
                {
                    LERROR("StopSerialModbusServo Error: {} ");
                    // 这里应该把状态改成 错误状态 todo();
                }
            }

            hr::store::StoreFactory::GetState()->RunCommandStopped(); // 设置停止完成状态
        }
    }
}
