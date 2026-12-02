#pragma once

#include <cstdint>
#include <string>
#include <utility>

namespace hr::action
{
    // 机械臂 Action：Execute 走 ZMQ 下发；Wait/Check 只读 RobotStateCache
    class ActionRobot
    {
    public:
        // 按 servo_config.yaml robot_tasks.task_id 执行（1→10）
        static std::pair<int, std::string> ExecuteRobotTask1(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask2(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask3(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask4(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask5(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask6(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask7(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask8(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask9(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask10(std::string param, uint64_t timeout);

        // 等待到达配置点位（按 sport_type 选笛卡尔/关节目标与对应误差）
        static std::pair<int, std::string> WaitRobotTask1(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask2(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask3(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask4(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask5(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask6(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask7(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask8(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask9(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask10(std::string param, uint64_t timeout);

        // 等待活跃任务结束（COMPLETED/FAILED 或无活跃），并 ClearActiveTask
        static std::pair<int, std::string> WaitRobotTaskIdle(std::string param, uint64_t timeout);

        // 读取机械臂变量；param 为变量名（对应 RequestGetVariableValue.name）
        static std::pair<int, std::string> GetRobotVariable(std::string param, uint64_t timeout);

        // 设置机械臂变量；param 格式: name=value
        static std::pair<int, std::string> SetRobotVariable(std::string param, uint64_t timeout);

        // 清除已结束的活跃任务（对应 ClearActiveTask）
        static std::pair<int, std::string> ClearRobotActiveTask(std::string param, uint64_t timeout);

    private:
        static std::pair<int, std::string> ExecuteByTaskId(int32_t task_id, uint64_t timeout);
        static std::pair<int, std::string> ExecuteWithPath(const std::string &task_key, const std::string &path,
                                                           uint64_t timeout);
        static std::pair<int, std::string> WaitByTaskId(int32_t task_id, uint64_t timeout);
    };
}
