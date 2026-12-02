#pragma once

#include <cstdint>
#include <mutex>
#include <string>
#include <utility>

#include "hr_robot_state_cache.hpp"

namespace hr::robot
{
    // 访问本地 elibot_control ControlService 的 ZMQ REQ 客户端。
    // 监控与命令各用独立 REQ socket，避免 FetchState 持锁堵死 Execute。
    class RobotZmqClient
    {
    public:
        static RobotZmqClient &Instance();

        // endpoint 为空则不连接；可重复调用以重连（同时重建监控/命令两路）
        // 仅监控线程调用；Action 不要 Init，避免抢 monitor 锁假死
        bool Init(const std::string &endpoint, int recv_timeout_ms);
        bool IsReady() const;
        // 命令通道是否已由监控 Init 建好（Action 只读此标志，不重连）
        bool IsCommandReady() const;

        // 拉机器人状态 + 活跃任务（仅走监控 socket）
        std::pair<int, std::string> FetchState(RobotStateSnapshot &out);

        // 以下走命令 socket
        std::pair<int, std::string> ExecuteRobotTask(const std::string &task_id, const std::string &task_path);
        std::pair<int, std::string> QueryActiveTask(ActiveTaskSnapshot &out);
        std::pair<int, std::string> ClearActiveTask(bool &cleared);
        std::pair<int, std::string> GetVariableValue(const std::string &name, std::string &value);
        std::pair<int, std::string> SetVariableValue(const std::string &name, const std::string &value);

    private:
        struct Channel
        {
            mutable std::mutex mutex;
            bool ready{false};
            void *ctx{nullptr};
            void *sock{nullptr};
        };

        RobotZmqClient() = default;
        ~RobotZmqClient();

        RobotZmqClient(const RobotZmqClient &) = delete;
        RobotZmqClient &operator=(const RobotZmqClient &) = delete;

        void CloseChannelUnlocked(Channel &ch);
        bool EnsureChannelUnlocked(Channel &ch);
        std::pair<int, std::string> RequestOn(Channel &ch, uint8_t req_type, const std::string &req_payload,
                                              uint8_t expect_reply_type, std::string &reply_payload);

        mutable std::mutex config_mutex_;
        std::string endpoint_;
        int recv_timeout_ms_{1000};

        Channel monitor_; // FetchState
        Channel command_; // Execute / Clear / Get / Set / QueryActiveTask
    };
}
