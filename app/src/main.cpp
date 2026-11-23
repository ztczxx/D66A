#include <memory>
#include <iostream>
#include "hr_config.hpp"
#include "hr_logger.hpp"
#include "hr_device.hpp"
#include <chrono>
#include "hr_thread.hpp"
#include "hr_store.hpp"
#include "hr_action.hpp"
#include <unordered_map>
int main(int argc, char *argv[])
{
    using namespace hr;

    // 参数1为配置文件路径 不包括文件名
    if (argc < 2)
    {
        std::cout << "Usage: " << argv[0] << " <config file path>" << std::endl;
        exit(-1);
    }
    {
        // 配置文件初始化
        auto result = config::ConfigFactory::Init(argv[1]);
        if (!result.first)
        {
            std::cout << "Init config failed: " << result.second << std::endl;
            exit(-1);
        }

        // 日志初始化
        logger::Logger::Init(config::ConfigFactory::GetLoggers());

        // 设备初始化
        LDEBUG("Init device");
        result = device::DeviceFactory::Init();
        if (!result.first)
        {
            LERROR("Init device failed: {}", result.second);
            exit(-1);
        }
        LDEBUG("Init device success");
        // 命令action 初始化
        LDEBUG("Init action");
        hr::action::Action::Init();
        LDEBUG("Init action success");

        LDEBUG("Init store");
        result = store::StoreFactory::Init();
        if (!result.first)
        {
            LERROR("Init device failed: {}", result.second);
            exit(-1);
        }
        LDEBUG("Init store success");
    }

    LDEBUG("Start thread");
    thread::ThreadFactory::Start();

    return 0;
}