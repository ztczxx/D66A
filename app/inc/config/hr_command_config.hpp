#pragma once

#include <iostream>
#include <yaml-cpp/yaml.h>

namespace hr::config
{

    class Command
    {
    public:
        struct SubCommand
        {
            std::string cmd;                             ///< 命令///< 命令
            uint32_t timeout;                            ///< 超时时间
            std::vector<std::vector<std::string>> locks; ///< 锁列表
            std::string fundesc;                         ///< 功能描述
            std::string param;                          ///< 参数
        };
        // 一条主命令
        struct CommandItem
        {
            std::string command;                          ///< 命令
            std::string desc;                             ///< 描述
            std::vector<std::vector<SubCommand>> seq_grp; ///< 序列组
        };
        // 内部锁
        struct InterLock
        {
            std::string subcmd;                          ///< 命令
            std::vector<std::vector<std::string>> locks; ///< 锁列表
        };

    private:
        std::unordered_map<std::string, CommandItem> items_;    // 命令
        std::unordered_map<std::string, InterLock> interlocks_; // 内部锁
    public:
        Command(const YAML::Node &node);
        int AppendCommand(const YAML::Node &node);

        const std::unordered_map<std::string, CommandItem> &GetCommands() const { return items_; }

        const std::pair<bool, std::shared_ptr<CommandItem>> GetCommand(const std::string &command_name) const
        {
            auto iter = items_.find(command_name);
            if (iter == items_.end())
            {
                return {false, nullptr};
            }
            return std::make_pair(true, std::make_shared<CommandItem>(iter->second));
        }

        const std::unordered_map<std::string, InterLock> &GetInterLocks() const { return interlocks_; }

        const std::pair<bool, std::shared_ptr<InterLock>> GetInterLock(const std::string &lock_name) const
        {
            auto iter = interlocks_.find(lock_name);
            if (iter == interlocks_.end())
            {
                return {false, nullptr};
            }
            return std::make_pair(true, std::make_shared<InterLock>(iter->second));
        }
    };
}