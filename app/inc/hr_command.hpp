#pragma once

#include <memory>
#include <hr_config.hpp>
#include "hr_store.hpp"
namespace hr::command
{
    int cmd_exec(std::shared_ptr<hr::config::Command::CommandItem> cmd_item, std::string task_id);
    int cmd_recover();
    int resume_run();
    // std::vector<hr::store::CmdResult> interlock_exec(const std::vector<hr::config::Command::SubCommand> &cmd_grp);
    std::vector<hr::store::CmdResult> cmd_group_exec(const std::vector<hr::config::Command::SubCommand> &cmd_grp);
}