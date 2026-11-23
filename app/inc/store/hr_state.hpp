#pragma once

#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include <memory>
#include "hr_config.hpp"
#include "Report.pb.h"
#include "hr_error.hpp"
#include <condition_variable>

namespace hr::store
{

    class Signal
    {
    private:
        std::mutex mtx;             // 定义互斥锁
        std::condition_variable cv; // 创建一个条件变量实例
        bool flag = false;

    public:
        void wait()
        {
            std::unique_lock<std::mutex> lck(mtx);
            cv.wait(lck, [this]()
                    { return flag; });
            flag = false;
        }

        // void reset()
        // {
        //     std::unique_lock<std::mutex> lck(mtx);
        //     flag = false;
        // }

        void notify()
        {
            std::unique_lock<std::mutex> lck(mtx);
            flag = true;
            cv.notify_one();
        }
    };

    enum class MainState
    {
        Idle,             // 空闲
        Running,          // 运行中
        Stopped,          // 已停止
        RunningFailed,    // 运行失败
        RunningCompleted, // 运行成功
        Stopping,         // 停止中
        // 恢复状态
        Restoring,
        // 恢复完成
        Restored,
        // 恢复失败
        RestoreFailed,
    };

    enum class ResultCodeType
    {
        Command, // 命令回码
        Lock,    // 锁返回码
        Error,   // 错误 一般是触发异常,这个开发的时候就要调试
    };

    struct CmdResult
    {
        ResultCodeType code_type; // 0 命令返回码 1 锁返回码 (如果返回类型是 锁返回码 那么基本肯定就是有错误了)
        int code;                 // 返回码 超时 modbus错误 停止
        std::string data;         // (锁返回码的情况 是锁名称) (需要返回值的情况)
        // std::string msg; // 返回一些文字信息给人看(可以不使用)
    };

    // 伺服恢复结果
    struct ServoRestoreResult
    {
        int16_t device_id;
        int32_t position;
        int code;
        std::string msg;
    };
    // 舵机恢复结果
    struct AngleServoRestoreResult
    {
        uint8_t device_id;
        int16_t angle;
        int code;
        std::string msg;
    };

    class State
    {

    private:
        // debug 锁
        mutable std::mutex _debug_mutex;
        // 是否处于调试模式，调试模式可以在上位机，运行伺服电机
        bool _is_debug = false;
        // 主状态锁
        std::shared_ptr<std::mutex> _mutex_ptr;
        // 主状态
        MainState _main_state = MainState::Idle;
        // 当前任务ID
        std::string task_id_;
        // 当前命令
        hr::config::Command::CommandItem _current_command;
        // 命令执行结果
        std::vector<std::vector<CmdResult>> _command_result;
        // 信号
        int _signal = 0;
        // 用来通知停止所有的伺服和夹爪等
        Signal signal_notify_;
        // 伺服最后一次工作点位
        std::unordered_map<int16_t, int32_t> servo_last_pos_;
        // 舵机最后一次工作点位
        std::unordered_map<uint8_t, int16_t> angle_servo_last_angle_;
        std::vector<ServoRestoreResult> servo_restore_result_;
        std::vector<AngleServoRestoreResult> angle_servo_restore_result_;

    public:
        State()
        {
            _mutex_ptr = std::make_shared<std::mutex>();
        }
        bool IsDebug() const
        {
            std::lock_guard<std::mutex> lock(_debug_mutex);
            return _is_debug;
        }

        void SetDebug(bool value)
        {
            std::lock_guard<std::mutex> lock(_debug_mutex);
            _is_debug = value;
        }

        std::shared_ptr<::service::ReportData> GetReportData()
        {
            // 读锁
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            std::shared_ptr<::service::ReportData> data_ptr = std::make_shared<::service::ReportData>();
            data_ptr->set_command(_current_command.command);
            data_ptr->set_desc(_current_command.desc);
            data_ptr->set_main_state(static_cast<int>(_main_state));
            data_ptr->set_task_id(task_id_);
            // 　设置序列组
            for (auto &seq_grp : _current_command.seq_grp)
            {
                ::service::SequenceGroup *seq_grp_ptr = data_ptr->add_sequence_groups();
                for (auto &sub_cmd : seq_grp)
                {
                    ::service::Subcommand *sub_cmd_ptr = seq_grp_ptr->add_subcommands();
                    sub_cmd_ptr->set_cmd(sub_cmd.cmd);
                    sub_cmd_ptr->set_timeout(sub_cmd.timeout);
                    sub_cmd_ptr->set_fundesc(sub_cmd.fundesc);
                }
            }

            // 设置命令组执行结果
            for (auto &cmd_result_vec : _command_result)
            {
                ::service::GroupResult *group_result_ptr = data_ptr->add_group_results();
                for (auto &cmd_result : cmd_result_vec)
                {
                    ::service::CmdResult *cmd_result_ptr = group_result_ptr->add_cmd_results();
                    cmd_result_ptr->set_code_type(static_cast<int>(cmd_result.code_type));
                    cmd_result_ptr->set_code(cmd_result.code);
                    cmd_result_ptr->set_data(cmd_result.data);
                }
            }

            // 设置伺服恢复数据
            data_ptr->mutable_servo_last_pos_()->insert(servo_last_pos_.begin(), servo_last_pos_.end());
            // 设置舵机恢复数据
            data_ptr->mutable_angle_servo_last_angle_()->insert(angle_servo_last_angle_.begin(), angle_servo_last_angle_.end());
            // 设置伺服恢复结果
            for (auto &result : servo_restore_result_)
            {
                ::service::ServoRestoreResult *result_ptr = data_ptr->add_servo_restore_result();
                result_ptr->set_device_id(result.device_id);
                result_ptr->set_position(result.position);
                result_ptr->set_code(result.code);
                result_ptr->set_msg(result.msg);
            }
            // 设置舵机恢复结果
            for (auto &result : angle_servo_restore_result_)
            {
                ::service::AngleServoRestoreResult *result_ptr = data_ptr->add_angle_servo_restore_result();
                result_ptr->set_device_id(result.device_id);
                result_ptr->set_angle(result.angle);
                result_ptr->set_code(result.code);
                result_ptr->set_msg(result.msg);
            }

            return data_ptr;
        }

        const int GetSignal() const
        {
            // 读锁
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            return _signal;
        }

        void ResetSignal()
        {
            // 写锁
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            _signal = 0;
        }

        void SendStopSignal()
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Running || _main_state == MainState::Restored)
            {
                _signal = hr::error::HR_STOP_SIGNAL_CODE;
            }
        }

        // new
        void AddServoLastPosition(int16_t servo_id, int32_t pos)
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Running)
            {
                servo_last_pos_[servo_id] = pos;
            }
        }

        // new
        void AddAngleServoLastAngle(uint8_t id, int16_t angle)
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Running)
            {
                angle_servo_last_angle_[id] = angle;
            }
        }

        // new
        // 伺服最后一次工作点位
        std::unordered_map<int16_t, int32_t> GetServoLastPositions()
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            return servo_last_pos_;
        }
        // 舵机最后一次工作点位
        std::unordered_map<uint8_t, int16_t> GetAngleServoLastAngles()
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            return angle_servo_last_angle_;
        }

        // std::shared_ptr<std::mutex> GetMainMutex()
        // {
        //     return _main_state_mutex_ptr;
        // }

        // 获取主状态
        // MainState GetMainState() const
        // {
        //     return _main_state;
        // }

        // // 设置主状态
        // void SetMainState(MainState value)
        // {
        //     _main_state = value;
        // }

        // 运行命令
        int RunCommandState(std::shared_ptr<hr::config::Command::CommandItem> command, std::string task_id)
        {
            // 锁定状态
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            task_id_ = task_id;
            if (_main_state == MainState::Idle || _main_state == MainState::RunningCompleted ||
                _main_state == MainState::RunningFailed || _main_state == MainState::Stopped ||
                _main_state == MainState::Restored || _main_state == MainState::RestoreFailed)
            {
                _main_state = MainState::Running;
                _current_command = *command;
                _command_result.clear();
                // new
                servo_last_pos_.clear();
                // new
                angle_servo_last_angle_.clear();
                // new
                servo_restore_result_.clear();
                // new
                angle_servo_restore_result_.clear();
                return 0;
            }

            return -1;
        }

        // 运行继续执行命令状态
        int RunResumeCommandState()
        {
            // 锁定状态
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Restored)
            {
                _main_state = MainState::Running;
                return 0;
            }
            return -1;
        }
        // 运行命令完成
        int RunCommandComplete()
        {
            // 锁定状态
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Running)
            {
                _main_state = MainState::RunningCompleted;
                return 0;
            }
            return -1;
        }
        // 运行命令失败
        int RunCommandFailed()
        {
            // 锁定状态
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Running)
            {
                _main_state = MainState::RunningFailed;
                StopSignalNotify(); // 发送信号,停止所有设备
                return 0;
            }
            return -1;
        }

        // 运行命令停止
        int RunCommandStopping()
        {
            // 锁定状态
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Running || _main_state == MainState::Restoring)
            {
                _main_state = MainState::Stopping; // 设置停止中
                StopSignalNotify();                // 发送信号,停止所有设备
                return 0;
            }
            return -1;
        }

        // 运行命令停止完成
        int RunCommandStopped()
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Stopping)
            {
                _main_state = MainState::Stopped;
                return 0;
            }
            return -1;
        }
        // 运行命令恢复
        int RunCommandRestoring()
        {

            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Stopped || _main_state == MainState::RunningFailed || _main_state == MainState::Restored || _main_state == MainState::RestoreFailed)
            {
                // new
                servo_restore_result_.clear();
                // new
                angle_servo_restore_result_.clear();
                _main_state = MainState::Restoring;
                return 0;
            }
            return -1;
        }

        // // 运行命令恢复完成
        // int RunCommandRestored()
        // {
        //     std::lock_guard<std::mutex> lock(*_mutex_ptr);
        //     if (_main_state == MainState::Restoring)
        //     {
        //         _main_state = MainState::Restored;
        //     }
        //     return 0;
        // }
        // // 运行命令恢复失败
        // int RunCommandRestoreFailed()
        // {
        //     std::lock_guard<std::mutex> lock(*_mutex_ptr);
        //     if (_main_state == MainState::Restoring)
        //     {
        //         _main_state = MainState::RestoreFailed;
        //     }
        //     return 0;
        // }
        // 设置恢复结果
        int SetRestoreResult(bool is_success)
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            if (_main_state == MainState::Restoring)
            {
                if(is_success){
                    _main_state = MainState::Restored;
                }else{
                    _main_state = MainState::RestoreFailed;
                }
            }
            return 0;
        }

        // 添加命令组执行结果
        void AddCommandGroupResult(std::vector<CmdResult> &results)
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            _command_result.push_back(results);
        }

        // new
        // 添加伺服恢复结果
        void AddServoRestoreResult(ServoRestoreResult &results)
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            servo_restore_result_.push_back(results);
        }

        // new
        // 添加角度伺服恢复结果
        void AddAngleServoRestoreResult(AngleServoRestoreResult &results)
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            angle_servo_restore_result_.push_back(results);
        }

        void StopSignalNotify()
        {
            signal_notify_.notify();
        }

        void WaitStopSignal()
        {
            signal_notify_.wait();
        }

        // void ResetStopSignal(){
        //     signal_notify_.reset();
        // }

        // 获得命令
        hr::config::Command::CommandItem &GetCommandItem()
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            return _current_command;
        }

        // 获得执行结果
        std::vector<std::vector<CmdResult>> &GetCommandResult()
        {
            std::lock_guard<std::mutex> lock(*_mutex_ptr);
            return _command_result;
        }
    };
}
