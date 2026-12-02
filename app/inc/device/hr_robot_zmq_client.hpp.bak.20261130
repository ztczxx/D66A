#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

#include "hr_robot_state_cache.hpp"

namespace hr::robot
{
    // 访问本地 elibot_control ControlService 的 ZMQ REQ 客户端（全程加锁，单 socket）
    class RobotZmqClient
    {
    public:
        static RobotZmqClient &Instance();

        // endpoint 为空则不连接；可重复调用以重连
        bool Init(const std::string &endpoint, int recv_timeout_ms);
        bool IsReady() const;

        // 拉机器人状态 + 活跃任务，合并进 snapshot（供监控线程写缓存）
        std::pair<int, std::string> FetchState(RobotStateSnapshot &out);

        // 执行任务：accepted 即成功返回 0（服务端异步跑）
        std::pair<int, std::string> ExecuteRobotTask(const std::string &task_id, const std::string &task_path);

        // 查询活跃任务
        std::pair<int, std::string> QueryActiveTask(ActiveTaskSnapshot &out);

        // 清除已结束的活跃任务（PENDING/RUNNING 会被拒绝）
        std::pair<int, std::string> ClearActiveTask(bool &cleared);

        // 设置 dashboard 变量：variable -set <name> <value>
        std::pair<int, std::string> SetVariableValue(const std::string &name, const std::string &value);

    private:
        RobotZmqClient() = default;
        ~RobotZmqClient();

        RobotZmqClient(const RobotZmqClient &) = delete;
        RobotZmqClient &operator=(const RobotZmqClient &) = delete;

        std::pair<int, std::string> Request(uint8_t req_type, const std::string &req_payload,
                                            uint8_t expect_reply_type, std::string &reply_payload);

        mutable std::mutex mutex_;
        bool ready_{false};
        std::string endpoint_;
        int recv_timeout_ms_{1000};

        // 用 void* 避免头文件暴露 zmq.hpp（实现文件持有真正对象）
        void *ctx_{nullptr};
        void *sock_{nullptr};

        void CloseUnlocked();
        bool EnsureSocketUnlocked();
    };
}
