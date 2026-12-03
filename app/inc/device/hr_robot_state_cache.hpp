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

    // 对应 ELITE::RobotMode / proto RobotStateReply.robot_mode
    enum class RobotMode : int32_t
    {
        Unknown = -2,              // 未知
        NoController = -1,         // 无控制器
        Disconnected = 0,          // 未连接
        ConfirmSafety = 1,         // 确认安全
        Booting = 2,               // 初始化
        PowerOff = 3,              // 下电
        PowerOn = 4,               // 上电
        Idle = 5,                  // 空闲
        Backdrive = 6,             // 反向驱动
        Running = 7,               // 正在运行
        UpdatingFirmware = 8,      // 升级固件
        WaitingCalibration = 9,    // 等待编码器标定
    };

    inline RobotMode ToRobotMode(int32_t v)
    {
        switch (v)
        {
        case static_cast<int32_t>(RobotMode::NoController):
            return RobotMode::NoController;
        case static_cast<int32_t>(RobotMode::Disconnected):
            return RobotMode::Disconnected;
        case static_cast<int32_t>(RobotMode::ConfirmSafety):
            return RobotMode::ConfirmSafety;
        case static_cast<int32_t>(RobotMode::Booting):
            return RobotMode::Booting;
        case static_cast<int32_t>(RobotMode::PowerOff):
            return RobotMode::PowerOff;
        case static_cast<int32_t>(RobotMode::PowerOn):
            return RobotMode::PowerOn;
        case static_cast<int32_t>(RobotMode::Idle):
            return RobotMode::Idle;
        case static_cast<int32_t>(RobotMode::Backdrive):
            return RobotMode::Backdrive;
        case static_cast<int32_t>(RobotMode::Running):
            return RobotMode::Running;
        case static_cast<int32_t>(RobotMode::UpdatingFirmware):
            return RobotMode::UpdatingFirmware;
        case static_cast<int32_t>(RobotMode::WaitingCalibration):
            return RobotMode::WaitingCalibration;
        default:
            return RobotMode::Unknown;
        }
    }

    inline const char *RobotModeName(RobotMode m)
    {
        switch (m)
        {
        case RobotMode::NoController:
            return "无控制器";
        case RobotMode::Disconnected:
            return "未连接";
        case RobotMode::ConfirmSafety:
            return "确认安全";
        case RobotMode::Booting:
            return "初始化";
        case RobotMode::PowerOff:
            return "下电";
        case RobotMode::PowerOn:
            return "上电";
        case RobotMode::Idle:
            return "空闲";
        case RobotMode::Backdrive:
            return "反向驱动";
        case RobotMode::Running:
            return "正在运行";
        case RobotMode::UpdatingFirmware:
            return "升级固件";
        case RobotMode::WaitingCalibration:
            return "等待编码器标定";
        default:
            return "未知";
        }
    }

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
        std::optional<RobotMode> robot_mode;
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
