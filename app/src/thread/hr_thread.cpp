#include "hr_thread.hpp"
#include "hr_stop_signal_thread.hpp"

#include "hr_command_thread.hpp"
#include "hr_servo_monitor_thread.hpp"
#include "hr_device.hpp"
#include "hr_battery_cabin_monitor_thread.hpp"
#include "hr_air_conditioning_monitor_thread.hpp"
#include "hr_control_board_monitor_thread.hpp"
#include "hr_logger.hpp"
#include "hr_sensor_monitor_thread.hpp"
#include "hr_sm45bl_monitor_thread.hpp"
#include "hr_robot_monitor_thread.hpp"

namespace hr::thread
{
    std::unordered_map<std::string, std::thread> ThreadFactory::_threads;

    void ThreadFactory::Start()
    {
        LDEBUG("Create StopSignal thread");
        // 急停线程
        _threads.emplace("StopSignal", std::thread([]()
                                                   { return hr::thread::StopSignalThread(); }));
        // 创建急停线程完成
        LDEBUG("Create StopSignal thread success");

        // 伺服监控任务
        LDEBUG("Create ServoMonitor thread");

        auto serials = hr::config::ConfigFactory::GetSerials(); // 串口 modbus 伺服监控
        for (auto &s : serials)
        {
            if (!s.second.IsModbus())
            {
                continue;
            }
            _threads.emplace("ServoMonitor(" + s.first + ")", std::thread([&s]()
                                                                          { return SerialModbusServoMonitor(s.first); }));
            // _threads.emplace("SM45BLMonitor(" + s.first + ")", std::thread([&s]()
            //                                                                { return SerialModbusSm45blMonitor(s.first); }));


        }
        LDEBUG("Create ServoMonitor thread success");

        LDEBUG("Create BatteryCabinMonitor thread");
        // 电池舱监控任务
        _threads.emplace("BatteryCabin", std::thread([]()
                                                     { return hr::thread::BatteryCabinMonitor(hr::device::DeviceFactory::GetBatteryCabin()); }));
        LDEBUG("Create BatteryCabinMonitor thread success");

        // 空调监控任务
        LDEBUG("Create AirConditioningMonitor thread");
        _threads.emplace("(AirConditioings)", std::thread([]()
                                                          { return AirConditioningMonitor(); }));

        LDEBUG("Create AirConditioningMonitor thread success");

        LDEBUG("Create ControlBoardMonitor thread");
        // 控制板监控任务
        _threads.emplace("ControlBoard", std::thread([]()
                                                     { return ControlBoardMonitor(); }));
        LDEBUG("Create ControlBoardMonitor thread success");

        // 命令任务
        _threads.emplace("command_task", std::thread([]()
                                                     {
                sleep(3);// 延时启动
                std::shared_ptr<hr::config::Main> c = hr::config::ConfigFactory::GetMain();
                return hr::thread::CommandTask(c->CommandBindAddress(), c->CommandBindContextNum()); }));
        // 命令服务
        _threads.emplace("a", std::thread([]()
                                          {
                sleep(3);// 延时启动
                std::shared_ptr<hr::config::Main> c = hr::config::ConfigFactory::GetMain();
                return hr::thread::CommandService(c->ServiceIpAddress(), c->ServiceIpPort()); }));
        // 传感器监控任务
        _threads.emplace("SensorMonitor", std::thread([]()
                                                      { return SensorMonitor(); }));

        // 机械臂状态：经 ZMQ 拉本地 elibot_control，写入 RobotStateCache
        LDEBUG("Create RobotZmqMonitor thread");
        _threads.emplace("RobotZmqMonitor", std::thread([]()
                                                        { return RobotZmqMonitor(); }));
        LDEBUG("Create RobotZmqMonitor thread success");

        for (auto &t : _threads)
        {
            t.second.join();
        }
    }

}