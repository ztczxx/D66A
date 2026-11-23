#include "hr_command_config.hpp"
#include "hr_logger.hpp"

namespace hr::config
{

    /*
    commands:
  - command: "EasyToCloseDoor"
    desc: "一键关顶盖门"
    seq_grp: # 序列组
      - - cmd: "ARM_ZeroPoint"
          timeout: 60000
          fundesc: "一键关门：机械手回原"
        - cmd: "ARM_ZeroPoin2"
          timeout: 60000
          fundesc: "一键关门：机械手回原"
      - - cmd: "ARM_ZeroPoint"
          timeout: 60000
          fundesc: "一键关门：机械手回原"
        - cmd: "ARM_ZeroPoin2"
          timeout: 60000
          fundesc: "一键关门：机械手回原"
    */

    Command::Command(const YAML::Node &node)
    {
        // 命令
        const auto &commands = node["commands"];
        for (auto &command : commands)
        {

            CommandItem commane_item;
            commane_item.command = command["command"].as<std::string>();
            commane_item.desc = command["desc"].as<std::string>();
            std::cout << ">> Parser Command command" << "(" << commane_item.command << ")"<< std::endl;
            // bool is_find = false;
            // if(commane_item.command == "CmdToFlyCondition_1"){
            //     is_find = true;
            // }
            for (auto &subcmd : command["seq_grp"])
            {
                std::cout << "Seq_grp" << std::endl;
                std::vector<SubCommand> subcmds;
                for (auto &subcmd_item : subcmd)
                {
                    SubCommand subcmd_item_;
                    subcmd_item_.cmd = subcmd_item["cmd"].as<std::string>();
                    subcmd_item_.timeout = subcmd_item["timeout"].as<uint32_t>();
                    subcmd_item_.fundesc = subcmd_item["fundesc"].as<std::string>();

                    std::cout << "cmd (" << subcmd_item_.cmd << ")"<< std::endl;

                    if (subcmd_item["param"]) {
                        subcmd_item_.param = subcmd_item["param"].as<std::string>();
                    }
                    for (auto &lock : subcmd_item["locks"])
                    {
                        std::vector<std::string> lock_items;
                        for (auto &lock_item : lock)
                        {
                            lock_items.emplace_back(lock_item.as<std::string>());
                        }
                        subcmd_item_.locks.emplace_back(std::move(lock_items));
                    }
                    subcmds.emplace_back(std::move(subcmd_item_));
                }
                commane_item.seq_grp.emplace_back(std::move(subcmds));
            }


            // if(is_find){
            //     std::cout << "find command " << std::endl;
            //     exit(1);
            // }


            items_.emplace(commane_item.command, std::move(commane_item));
        }

        // 锁
        const auto &interlocks = node["interlocks"];
        for (auto &lock : interlocks)
        {
            InterLock interlock;
            interlock.subcmd = lock["subcmd"].as<std::string>();
            for (auto &lock_item : lock["locks"])
            {
                std::vector<std::string> lock_items;
                for (auto &lock_item_item : lock_item)
                {
                    lock_items.emplace_back(lock_item_item.as<std::string>());
                }
                interlock.locks.emplace_back(std::move(lock_items));
            }
            interlocks_.emplace(interlock.subcmd, std::move(interlock));
        }
    }

    int Command::AppendCommand(const YAML::Node &node){
        // 命令
        const auto &commands = node["commands"];
        for (auto &command : commands)
        {

            CommandItem commane_item;
            commane_item.command = command["command"].as<std::string>();
            commane_item.desc = command["desc"].as<std::string>();
            std::cout << ">> Parser Command command" << "(" << commane_item.command << ")"<< std::endl;
            for (auto &subcmd : command["seq_grp"])
            {
                std::cout << "Seq_grp" << std::endl;
                std::vector<SubCommand> subcmds;
                for (auto &subcmd_item : subcmd)
                {
                    SubCommand subcmd_item_;
                    subcmd_item_.cmd = subcmd_item["cmd"].as<std::string>();
                    subcmd_item_.timeout = subcmd_item["timeout"].as<uint32_t>();
                    subcmd_item_.fundesc = subcmd_item["fundesc"].as<std::string>();

                    std::cout << "cmd (" << subcmd_item_.cmd << ")"<< std::endl;

                    if (subcmd_item["param"]) {
                        subcmd_item_.param = subcmd_item["param"].as<std::string>();
                    }
                    for (auto &lock : subcmd_item["locks"])
                    {
                        std::vector<std::string> lock_items;
                        for (auto &lock_item : lock)
                        {
                            lock_items.emplace_back(lock_item.as<std::string>());
                        }
                        subcmd_item_.locks.emplace_back(std::move(lock_items));
                    }
                    subcmds.emplace_back(std::move(subcmd_item_));
                }
                commane_item.seq_grp.emplace_back(std::move(subcmds));
            }

            items_.emplace(commane_item.command, std::move(commane_item));
        }

        // 锁
        const auto &interlocks = node["interlocks"];
        for (auto &lock : interlocks)
        {
            InterLock interlock;
            interlock.subcmd = lock["subcmd"].as<std::string>();
            for (auto &lock_item : lock["locks"])
            {
                std::vector<std::string> lock_items;
                for (auto &lock_item_item : lock_item)
                {
                    lock_items.emplace_back(lock_item_item.as<std::string>());
                }
                interlock.locks.emplace_back(std::move(lock_items));
            }
            interlocks_.emplace(interlock.subcmd, std::move(interlock));
        }

        return 0;
    }

}