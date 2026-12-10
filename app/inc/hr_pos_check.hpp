#pragma once
#include "hr_config.hpp"
#include "hr_robot_state_cache.hpp"
#include "hr_store.hpp"

namespace hr
{
    class PosCheck
    {
    private:
        // 是否在目标点位内（一维伺服）
        static bool IsPosition(uint32_t target_pos, int32_t current_pos, uint16_t tolerance);
        // 是否在笛卡尔目标点位内（机械臂）
        static bool IsCartesianPosition(const hr::robot::RobotPose &pose,
                                        const hr::config::ServoConfig::robot_pos_cartesian &target,
                                        const hr::config::ServoConfig::robot_tolerance_cartesian &tol);
        // 按 variable_path 取 robot_tasks 中的笛卡尔目标（多任务同名时取首个）
        static bool FindCartesianTarget(const hr::config::ServoConfig::UavConfig &uav,
                                        const std::string &variable_path,
                                        hr::config::ServoConfig::robot_pos_cartesian &out);

    public:
        static void CheckPos(uint16_t servo_id, int32_t position, int64_t timeout_ms);
    };

}
