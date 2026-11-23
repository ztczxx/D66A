#pragma once

#include "hr_action_set_pos.hpp"
#include "hr_logger.hpp"
#include <vector>
#include <algorithm>
namespace hr::action
{
    class ActionCommand
    {
    private:
        typedef std::function<std::pair<int, std::string>(std::string, uint64_t)> CmdFunc;
        static std::unordered_map<std::string, CmdFunc> cmd_map;
        static std::unordered_map<std::string, CmdFunc> feedback_map;
        static std::shared_ptr<ActionSetPos> action_instance_ptr;

    public:
        ActionCommand() = delete;

        // 初始化函数映射
        static int Init(std::shared_ptr<ActionSetPos> instance_ptr);

        // 调用指定的命令
        static std::pair<int, std::string> CallCmd(const std::string &name, const std::string &param, uint64_t timeout);

        // 调用指定的原点反馈
        static std::pair<int, std::string> CallLimit(const std::string &name, const std::string &param, uint64_t timeout);

        // 获取所有可用命令列表
        static std::vector<std::string> GetAvailableCommands();

        // 获取所有可用反馈列表
        static std::vector<std::string> GetAvailableFeedbacks();

        // 检查命令是否存在
        static bool HasCommand(const std::string &name);

        // 检查反馈是否存在
        static bool HasFeedback(const std::string &name);
    };
}