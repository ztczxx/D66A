#include "hr_robot_proxy_config.hpp"

namespace hr::config
{
    RobotProxy::RobotProxy(const YAML::Node &node)
    {
        if (node["enabled"])
        {
            enabled_ = node["enabled"].as<bool>();
        }
        else
        {
            enabled_ = true;
        }

        endpoint_ = node["endpoint"].as<std::string>();
        if (node["poll_cycle_ms"])
        {
            poll_cycle_ms_ = node["poll_cycle_ms"].as<uint64_t>();
        }
        if (node["recv_timeout_ms"])
        {
            recv_timeout_ms_ = node["recv_timeout_ms"].as<uint64_t>();
        }
        if (node["retry_count"])
        {
            retry_count_ = node["retry_count"].as<uint32_t>();
        }
        if (retry_count_ < 1)
        {
            retry_count_ = 1;
        }

        if (node["tasks"])
        {
            for (auto it = node["tasks"].begin(); it != node["tasks"].end(); ++it)
            {
                tasks_.emplace(it->first.as<std::string>(), it->second.as<std::string>());
            }
        }
    }

    std::string RobotProxy::TaskPath(const std::string &key) const
    {
        auto it = tasks_.find(key);
        if (it == tasks_.end())
        {
            return {};
        }
        return it->second;
    }
}
