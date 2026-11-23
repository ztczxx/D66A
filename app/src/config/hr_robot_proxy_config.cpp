#include "hr_robot_proxy_config.hpp"
#include <stdexcept>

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

        if (node["origin"])
        {
            const auto &origin = node["origin"];
            if (origin["tolerance"])
            {
                origin_.tolerance = origin["tolerance"].as<double>();
            }
            if (origin["joint_positions"])
            {
                const auto joints = origin["joint_positions"].as<std::vector<double>>();
                if (joints.size() != 6)
                {
                    throw std::runtime_error("robot_proxy.origin.joint_positions must have 6 elements");
                }
                for (size_t i = 0; i < 6; ++i)
                {
                    origin_.joint_positions[i] = joints[i];
                }
            }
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
