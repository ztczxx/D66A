#pragma once

#include <cstdint>
#include <thread>
#include "hr_device.hpp"
#include "hr_logger.hpp"
#include <unordered_map>
#include <string>
#include "hr_action_command.hpp"
namespace hr::action
{
    class Action
    {

    public:
        static int Init()
        {
            std::shared_ptr<hr::action::ActionSetPos> instance_ptr = std::make_shared<hr::action::ActionSetPos>(hr::config::ConfigFactory::GetServoConfig());
            if (ActionCommand::Init(instance_ptr) != 0)
            {
                LERROR("ActionCommand::Init failed");
                exit(-1);
            }
            return 0;
        }
    };
}