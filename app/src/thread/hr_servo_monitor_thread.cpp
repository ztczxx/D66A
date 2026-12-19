#include "hr_servo_monitor_thread.hpp"
#include "hr_device.hpp"
#include <iostream>
#include <thread>
#include "hr_store.hpp"
#include <unordered_map>
#include "hr_logger.hpp"
#include "hr_cache.hpp"
#include "hr_servo_util.hpp"
#include "hr_pos_check.hpp"

namespace hr::thread
{

    int SerialModbusServoMonitor(const std::string &serial_name)
    {

        hr::store::Cache::ServoStatus servo_status;

        auto cache = hr::store::StoreFactory::GetCache();
        const uint8_t retry_count = 1;
        const long long expire_ms = 3000;
        uint64_t sleep_ms = 300;
        int res;

        // 　获得所有串口
        auto &servos = hr::device::DeviceFactory::GetServos();
        // 找到当前串口的伺服
        std::unordered_map<uint16_t, std::shared_ptr<hr::device::Servo>> servo_map;
        for (auto &s : servos)
        {
            if (s.second->GetPortName() == serial_name && s.second->GetPortType() == "Serial")
            {
                servo_map.emplace(s.second->GetServoId(), s.second);
            }
        }

        while (true)
        {

            if (servo_map.empty())
            {
                LERROR("No servo found on " + serial_name);
                return -1;
            }

            for (auto &[id, servo] : servo_map)
            {

                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                servo_status.servo_id = id;
                LDEBUG("Servo " + std::to_string(id) + " GetRealtimePosition");
                res = hr::device::ServoUtil::GetRealtimePosition(servo, servo_status.position, retry_count);
                if (res != 0)
                {
                    hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, false);
                    LERROR("Servo " + std::to_string(id) + " GetRealtimePosition failed Error:(" + modbus_strerror(res) + ")");
                    continue;
                }

                // 检测伺服点
                hr::PosCheck::CheckPos(id, servo_status.position, 3000);

                hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, true);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                LDEBUG("Servo " + std::to_string(id) + " GetRealtimeSpeed");
                res = hr::device::ServoUtil::GetRealtimeSpeed(servo, servo_status.speed, retry_count);
                if (res != 0)
                {
                    hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, false);
                    LERROR("Servo " + std::to_string(id) + " GetRealtimeSpeed failed Error:(" + modbus_strerror(res) + ")");
                    continue;
                }

                hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, true);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                LDEBUG("Servo " + std::to_string(id) + " GetFaultCode");
                res = hr::device::ServoUtil::GetFaultCode(servo, servo_status.fault_code, retry_count);
                if (res != 0)
                {
                    hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, false);
                    LERROR("Servo " + std::to_string(id) + " GetFaultCode failed Error:(" + modbus_strerror(res) + ")");
                    continue;
                }
                hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, true);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                LDEBUG("Servo " + std::to_string(id) + " GetRealtimeTorque");
                res = hr::device::ServoUtil::GetRealtimeTorque(servo, servo_status.torque, retry_count);
                if (res != 0)
                {
                    hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, false);
                    LERROR("Servo " + std::to_string(id) + " GetRealtimeTorque failed Error:(" + modbus_strerror(res) + ")");
                    continue;
                }
                LINFO("FUN {} L {} Servo {} GetRealtimeTorque {}", __FUNCTION__, __LINE__, id, servo_status.torque);

                hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, true);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                LDEBUG("Servo " + std::to_string(id) + " GetDi");
                res = hr::device::ServoUtil::GetDi(servo, servo_status.di, retry_count);
                if (res != 0)
                {
                    hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, false);
                    LERROR("Servo " + std::to_string(id) + " GetDi failed Error:(" + modbus_strerror(res) + ")");
                    continue;
                }
                hr::store::StoreFactory::GetCache()->SetServoWorkCount(id, true);
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                LINFO("Servo " + std::to_string(id) + " save to cache");
                servo_status.ts = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
                int res = cache->SetServo(servo_status, expire_ms);
                if (res < 0)
                {
                    LERROR("Servo " + std::to_string(id) + " save to cache failed Error:(" + std::to_string(res) + ")");
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
}
