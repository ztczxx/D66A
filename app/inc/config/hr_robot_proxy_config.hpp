#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <yaml-cpp/yaml.h>

namespace hr::config
{
    class RobotProxy
    {
    public:
        RobotProxy() = delete;
        explicit RobotProxy(const YAML::Node &node);

        bool Enabled() const { return enabled_; }
        const std::string &Endpoint() const { return endpoint_; }
        uint64_t PollCycleMs() const { return poll_cycle_ms_; }
        uint64_t RecvTimeoutMs() const { return recv_timeout_ms_; }
        uint32_t RetryCount() const { return retry_count_; }
        const std::unordered_map<std::string, std::string> &Tasks() const { return tasks_; }

        // 按配置键取 task 路径；不存在返回空串
        std::string TaskPath(const std::string &key) const;

    private:
        bool enabled_{false};
        std::string endpoint_;
        uint64_t poll_cycle_ms_{100};
        uint64_t recv_timeout_ms_{1000};
        uint32_t retry_count_{3};
        std::unordered_map<std::string, std::string> tasks_;
    };
}
