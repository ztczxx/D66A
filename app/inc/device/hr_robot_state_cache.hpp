#pragma once

#include <array>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

namespace hr::robot
{
    // 机巢侧机械臂状态缓存：由 ZMQ 监控线程写入，Wait/Check 只读
    struct RobotPose
    {
        uint64_t timestamp{0};
        std::array<double, 6> joint_positions{};
        std::array<double, 6> tcp_pose{};
    };

    enum class ActiveTaskStatus
    {
        None = 0,
        Pending,
        Running,
        Completed,
        Failed,
        Unspecified,
    };

    struct ActiveTaskSnapshot
    {
        bool has_active{false};
        std::string task_id;
        ActiveTaskStatus status{ActiveTaskStatus::None};
        std::string path;
        std::string message;
        int32_t robot_task_error{0};
    };

    struct RobotStateSnapshot
    {
        bool valid{false};
        int64_t updated_ms{0};
        std::optional<RobotPose> pose;
        std::optional<int32_t> robot_mode;
        std::optional<std::string> task_status; // dashboard Playing/Paused/Stopped
        ActiveTaskSnapshot active_task;
    };

    class RobotStateCache
    {
    public:
        static RobotStateCache &Instance();

        void SetState(const RobotStateSnapshot &snapshot);
        RobotStateSnapshot GetState() const;
        void Clear();

    private:
        RobotStateCache() = default;
        mutable std::mutex mutex_;
        RobotStateSnapshot state_{};
    };
}
