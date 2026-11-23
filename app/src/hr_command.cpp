#include "hr_command.hpp"

#include "hr_store.hpp"
#include "hr_config.hpp"
#include <future>
#include <vector>
#include "hr_action_command.hpp"
#include "hr_error.hpp"
#include "hr_sm45bl_util.hpp"
#include "hr_servo_util.hpp"
#include "hr_config.hpp"
namespace hr::command
{

    int cmd_exec(std::shared_ptr<hr::config::Command::CommandItem> cmd_item, std::string task_id)
    {

        // DEBUG
        std::ofstream file("RUN_LOG.txt", std::ios::app);
        auto state = hr::store::StoreFactory::GetState();

        // 获得命令引用
        auto command_item = state->GetCommandItem();
        // 获得结果引用
        auto &command_results = state->GetCommandResult();
        // DEBUG
        file << "开始运行命令: 命令名是:<<" << command_item.command << ">>" << std::endl;
        file << "命令数量是：" << command_item.seq_grp.size() << std::endl;
        file << "已经执行的结果数量是：" << command_results.size() << std::endl;

        // 遍历按序列号分组的任务映射表
        for (const auto &group : cmd_item->seq_grp)
        {

            // DEBUG
            file << "-->>开始执行一条命令组 当前结果数量是：" << state->GetCommandResult().size() << std::endl;
            std::vector<hr::store::CmdResult> results = cmd_group_exec(group);
            // DEBUG
            file << "结束执行一条命令组 当前结果数量是：" << state->GetCommandResult().size() << std::endl;
            // 添加结果到结果状态中
            file << "添加结果到结果状态中" << std::endl;
            state->AddCommandGroupResult(results);
            // DEBUG
            file << "-->>结束执行一条命令组 当前结果数量是：" << state->GetCommandResult().size() << std::endl;
            // 这里要判断状态
            bool is_error = false, is_stop = false;
            for (auto &result : results)
            {
                if (result.code != 0)
                {
                    // 如果是停止信号
                    if (result.code == hr::error::HR_STOP_SIGNAL_CODE)
                    {
                        is_stop = true; // 获得了停止信号
                    }
                    else
                    {
                        is_error = true; // 错误
                        break;
                    }
                }
            }
            // 检测错误或者停止
            if (is_error)
            {
                file.close();
                LDEBUG("command exec failed");
                state->RunCommandFailed();
                return 0; // 退出不继续执行
            }
            else if (is_stop)
            {
                file.close();
                LDEBUG("command exec stop");
                state->RunCommandStopping(); // 运行命令停止中
                return 0;                    // 退出不继续执行
            }
        }
        file.close();
        // 执行结束后状态还是运行的话,设置状态为运行完成
        state->RunCommandComplete();
        LDEBUG("command exec complete");
        return 0;
    }

    // new
    // 命令恢复
    int cmd_recover()
    {
        // 获得要恢复的伺服列表
        auto state = hr::store::StoreFactory::GetState();
        auto servos = state->GetServoLastPositions();
        auto angle_servos = state->GetAngleServoLastAngles();

        // 伺服恢复结果
        std::vector<std::future<hr::store::ServoRestoreResult>> servo_futures;
        for (auto &[id, pos] : servos)
        {
            auto fut = std::async(
                std::launch::async, [id, pos]() -> hr::store::ServoRestoreResult
                {
                    int signal = 0;
                    auto result = hr::store::ServoRestoreResult{};
                    try
                    {

                        result.device_id = id;
                        result.position = pos;

                        auto uav_config = hr::config::ConfigFactory::GetServoConfig()->GetUavConfig();
                        int ret = hr::device::ServoUtil::ServoRunToPosition(id, pos, uav_config.go_to_speed.at(id).speed, uav_config.go_to_speed.at(id).acc_time, uav_config.retry_count, 10000, signal);
                        if (ret != 0)
                        {

                            result.code = ret;
                            result.msg = "servo run to position failed servo id:" + std::to_string(id);
                            return result;
                        }
                        // 等待伺服到位置
                        ret = hr::device::ServoUtil::WaitServoPosition(id, pos, 300, 5, 120000, signal);
                        if (ret != 0)
                        {
                            result.code = ret;
                            result.msg = "servo wait position failed servo id:" + std::to_string(id);
                            return result;
                        }
                    }
                    catch (const std::exception &e)
                    {
                        result.code = -1;
                        result.msg = "servo recover failed servo id:" + std::to_string(id) + " error:" + e.what();
                    } //
                    return result; //
                } //
            );
            servo_futures.push_back(std::move(fut));
        }
        // 角度伺服恢复结果
        std::vector<std::future<hr::store::AngleServoRestoreResult>> angle_servo_futures;
        for (auto &[id, angle] : angle_servos)
        {
            auto fut = std::async(
                std::launch::async, [id, angle]() -> hr::store::AngleServoRestoreResult
                {
                    int signal = 0;
                    auto result = hr::store::AngleServoRestoreResult{}; //
                    try
                    {
                        result.device_id = id;
                        result.angle = angle;
                        int ret = hr::device::Sm45BlUtil::RunToAngle(id, angle, 5, 5000, signal);
                        if (ret != 0)
                        {
                            result.code = ret;
                            result.msg = "angle servo run to angle failed angle servo id:" + std::to_string(id);
                            return result;
                        }

                        ret = hr::device::Sm45BlUtil::WaitAngle(id, angle, 5, 5, 10000, signal);
                        if (ret != 0)
                        {
                            result.code = ret;
                            result.msg = "angle servo wait angle failed angle servo id:" + std::to_string(id);
                            return result;
                        }
                    }
                    catch (const std::exception &e)
                    {
                        result.code = -1;
                        result.msg = "angle servo recover failed angle servo id:" + std::to_string(id) + " error:" + e.what();
                    }
                    return result; //
                } //
            );
            angle_servo_futures.push_back(std::move(fut));
        }
        bool is_success = true;
        // 等待伺服结果
        for (auto &future : servo_futures)
        {
            // 等待所有任务完成
            future.wait();
            auto result = future.get();
            state->AddServoRestoreResult(result);
            if (result.code != 0)
            {
                is_success = false;
            }
        }

        // 等待角度伺服结果
        for (auto &future : angle_servo_futures)
        {
            // 等待所有任务完成
            future.wait();
            auto result = future.get();
            state->AddAngleServoRestoreResult(result);
            if (result.code != 0)
            {
                is_success = false;
            }
        }

        state->SetRestoreResult(is_success);

        return 0;
    }

    // new
    // 继续运行函数
    int resume_run()
    {

        // DEBUG
        std::ofstream file("RESUME_LOG.txt", std::ios::app);

        auto state = hr::store::StoreFactory::GetState();
        // 获得命令引用
        auto command_item = state->GetCommandItem();
        // 获得结果引用
        auto &command_results = state->GetCommandResult();
        // DEBUG
        file << "开始恢复运行命令: 命令名是:<<" << command_item.command << ">>" << std::endl;
        file << "命令数量是：" << command_item.seq_grp.size() << std::endl;
        file << "已经执行的结果数量是：" << command_results.size() << std::endl;
        if (command_results.empty())
        {
            return 0;
        }
        // 删除最后一个结果
        command_results.pop_back();

        // 查看结果数量
        auto exec_count = command_results.size();

        // 执行命令跳过有执行结果的命令
        // 获得执行命令的迭代器
        auto exec_iter = command_item.seq_grp.begin() + exec_count; // 跳过已经执行过的命令
        // DEBUG
        file << "删除最后一个结果后数量是：" << exec_count << "开始从第(" << exec_count << ")个索引开始执行" << std::endl;
        for (auto iter = exec_iter; iter != command_item.seq_grp.end(); ++iter)
        {
            // DEBUG
            file << "-->>开始执行一条命令组 当前结果数量是：" << state->GetCommandResult().size() << std::endl;
            std::vector<hr::store::CmdResult> results = cmd_group_exec(*iter);
            // DEBUG
            file << "结束执行一条命令组 当前结果数量是：" << state->GetCommandResult().size() << std::endl;
            // 添加结果到结果状态中
            file << "添加结果到结果状态中" << std::endl;
            state->AddCommandGroupResult(results);
            // DEBUG
            file << "-->>结束执行一条命令组 当前结果数量是：" << state->GetCommandResult().size() << std::endl;
            // 这里要判断状态
            bool is_error = false, is_stop = false;
            for (auto &result : results)
            {
                if (result.code != 0)
                {
                    // 如果是停止信号
                    if (result.code == hr::error::HR_STOP_SIGNAL_CODE)
                    {
                        is_stop = true; // 获得了停止信号
                    }
                    else
                    {
                        is_error = true; // 错误
                        break;
                    }
                }
            }
            // 检测错误或者停止
            if (is_error)
            {
                file.close();
                LDEBUG("command exec failed");
                state->RunCommandFailed();
                return 0; // 退出不继续执行
            }
            else if (is_stop)
            {
                file.close();
                LDEBUG("command exec stop");
                state->RunCommandStopping(); // 运行命令停止中
                return 0;                    // 退出不继续执行
            }
        }
        file.close();
        // 执行结束后状态还是运行的话,设置状态为运行完成
        state->RunCommandComplete();
        LDEBUG("command exec complete");
        return 0;
    }

    // // 锁执行
    // std::vector<hr::store::CmdResult> interlock_exec(const std::vector<hr::config::Command::SubCommand> &cmd_grp)
    // {
    //     std::vector<std::future<hr::store::CmdResult>> futures;
    //     std::vector<hr::store::CmdResult> results;
    //     LWARN("=====开始执行锁组=====");
    //     auto subcmd_exec = [](hr::config::Command::SubCommand subcmd)
    //     {
    //         hr::store::CmdResult cmd_result;
    //         cmd_result.code_type = hr::store::ResultCodeType::Lock;
    //         try
    //         {
    //             // 查看命令锁是否存在
    //             auto [valid, interlock] = hr::config::ConfigFactory::GetCommand()->GetInterLock(subcmd.cmd);
    //             // 创建返回结果

    //             if (!valid)
    //             {
    //                 cmd_result.code = hr::error::HR_LOCK_NOT_EXIST;
    //                 cmd_result.data = "false";
    //                 // cmd_result.data = subcmd.cmd + " 命令锁不存在";
    //                 LERROR("{} 命令锁不存在", subcmd.cmd);
    //                 return cmd_result;
    //             }

    //             // 命令是否没有限制
    //             if (interlock->locks.empty())
    //             {
    //                 // 锁下没有限制
    //                 cmd_result.code = hr::error::HR_SUCCESS_CODE;
    //                 cmd_result.data = "true";
    //             }

    //             bool verify_success = true; // 成功标志,默认为成功
    //             // 遍历锁组
    //             for (const auto &lock_items : interlock->locks)
    //             {

    //                 verify_success = true;
    //                 // 遍历每个锁组下的单个锁
    //                 for (const auto lock : lock_items)
    //                 {
    //                     // 执行锁命令
    //                     auto [res, data] = hr::action::ActionCommand::CallLimit(lock, "", 0);
    //                     LWARN("锁执行结果 res {} data {}", res, data);
    //                     // 如果执行失败
    //                     if (res != 0)
    //                     {
    //                         LWARN("锁执行错误失败: {}", lock);
    //                         cmd_result.code = res;
    //                         cmd_result.data = "false";
    //                         // cmd_result.data = " 锁执行错误: " + lock;
    //                         return cmd_result;
    //                     }
    //                     // 锁执行成功 判断结果
    //                     if (data != "true")
    //                     {
    //                         LWARN("锁执行失败: {}", lock);
    //                         // 一组中有一个失败,不执行下一个锁了,直接判断下一组锁
    //                         verify_success = false;
    //                         break;
    //                     }
    //                 }
    //                 // 如果有一组锁执行成功了,直接跳出循环返回成功
    //                 if (verify_success)
    //                 {
    //                     break; // 锁执行成功
    //                 }
    //             }

    //             cmd_result.code = 0;
    //             if (verify_success)
    //             {
    //                 LWARN("锁执行成功");
    //                 cmd_result.data = "true";
    //             }
    //             else
    //             {
    //                 LWARN("锁执行失败");
    //                 cmd_result.data = "false";
    //             }
    //             return cmd_result;
    //         }
    //         catch (const std::exception &e)
    //         {
    //             cmd_result.code = hr::error::HR_LOCK_NOT_EXIST;
    //             cmd_result.data = "false";
    //             // res.data = subcmd.cmd + " 命令锁不存在";
    //             LERROR("{} 命令锁不存在 {} ", subcmd.cmd, e.what());
    //             return cmd_result;
    //         } //
    //     };

    //     // 遍历当前序列号下的所有子命令
    //     for (auto &subcmd : cmd_grp)
    //     {
    //         // 将每个任务包装为异步任务并启动，存储future对象到futures中
    //         futures.push_back(std::async(std::launch::async, subcmd_exec, subcmd));
    //     }
    //     // 等待结果
    //     for (auto &future : futures)
    //     {
    //         // 等待所有任务完成
    //         future.wait();
    //         auto val = future.get();
    //         results.push_back(val);
    //     }

    //     return results;
    // }

    // 组命令执行
    std::vector<hr::store::CmdResult> cmd_group_exec(const std::vector<hr::config::Command::SubCommand> &cmd_grp)
    {

        std::vector<std::future<hr::store::CmdResult>> futures;
        std::vector<hr::store::CmdResult> results;

        // 遍历当前序列号下的所有子命令
        for (auto &subcmd : cmd_grp)
        {
            // 将每个任务包装为异步任务并启动，存储future对象到futures中
            futures.push_back(std::async(std::launch::async, [subcmd]() -> hr::store::CmdResult

                                         {
                                             try
                                             {

                                                 hr::store::CmdResult cmd_result;
                                                 cmd_result.code_type = hr::store::ResultCodeType::Command;
                                                 LINFO("执行命令: {}", subcmd.cmd);
                                                 auto [res, data] = hr::action::ActionCommand::CallCmd(subcmd.cmd, subcmd.param, subcmd.timeout);
                                                 cmd_result.code = res;
                                                 cmd_result.data = "";
                                                 return cmd_result;
                                             }
                                             catch (const std::exception &e)
                                             {
                                                 hr::store::CmdResult res;
                                                 res.code_type = hr::store::ResultCodeType::Command;
                                                 res.code = hr::error::HR_CMD_NOT_EXIST;
                                                 res.data = "命令不存在";
                                                 LERROR("命令执行异常: {} ({})", e.what(), subcmd.cmd);
                                                 return res;
                                             } //
                                         } //
                                         ) //
            );
        }
        // 等待结果
        for (auto &future : futures)
        {
            // 等待所有任务完成
            future.wait();
            auto val = future.get();
            results.push_back(val);
        }

        return results;
    }
}