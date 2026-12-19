#pragma once

#include <cstdint>
#include <string>
#include <utility>

namespace hr::robot
{
    struct RobotPose;
}

namespace hr::action
{
    // 机械臂 Action：Execute 走 ZMQ 下发；Wait/Check 只读 RobotStateCache
    class ActionRobot
    {
    public:
        // 读变量（servo_config.yaml robot_tasks.variable_path），与对应任务点位比对（1→63）
        static std::pair<int, std::string> CheckRobotTask1(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask2(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask3(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask4(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask5(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask6(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask7(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask8(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask9(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask10(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask11(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask12(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask13(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask14(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask15(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask16(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask17(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask18(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask19(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask20(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask21(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask22(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask23(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask24(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask25(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask26(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask27(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask28(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask29(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask30(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask31(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask32(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask33(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask34(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask35(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask36(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask37(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask38(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask39(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask40(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask41(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask42(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask43(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask44(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask45(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask46(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask47(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask48(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask49(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask50(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask51(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask52(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask53(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask54(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask55(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask56(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask57(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask58(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask59(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask60(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask61(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask62(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckRobotTask63(std::string param, uint64_t timeout);

        // 按 servo_config.yaml robot_tasks.task_id 执行（1→63）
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
        static std::pair<int, std::string> ExecuteRobotTask11(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask12(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask13(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask14(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask15(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask16(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask17(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask18(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask19(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask20(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask21(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask22(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask23(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask24(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask25(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask26(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask27(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask28(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask29(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask30(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask31(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask32(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask33(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask34(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask35(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask36(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask37(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask38(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask39(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask40(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask41(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask42(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask43(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask44(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask45(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask46(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask47(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask48(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask49(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask50(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask51(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask52(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask53(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask54(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask55(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask56(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask57(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask58(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask59(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask60(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask61(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask62(std::string param, uint64_t timeout);
        static std::pair<int, std::string> ExecuteRobotTask63(std::string param, uint64_t timeout);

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
        static std::pair<int, std::string> WaitRobotTask11(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask12(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask13(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask14(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask15(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask16(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask17(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask18(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask19(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask20(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask21(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask22(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask23(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask24(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask25(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask26(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask27(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask28(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask29(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask30(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask31(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask32(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask33(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask34(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask35(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask36(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask37(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask38(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask39(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask40(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask41(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask42(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask43(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask44(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask45(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask46(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask47(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask48(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask49(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask50(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask51(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask52(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask53(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask54(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask55(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask56(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask57(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask58(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask59(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask60(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask61(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask62(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRobotTask63(std::string param, uint64_t timeout);

        // 等到可再 Execute：无活跃任务、模式允许、task_status 为 Task is stopped；不清槽
        static std::pair<int, std::string> WaitRobotTaskIdle(std::string param, uint64_t timeout);

        // 等待左/右安全点（v_pick_up_left_slot_b / v_pick_up_right_slot_b）：在线、无任务运行、位姿到位
        static std::pair<int, std::string> WaitLeftSafePoint(std::string param, uint64_t timeout);
        static std::pair<int, std::string> WaitRightSafePoint(std::string param, uint64_t timeout);
        // 左或右安全点任一到位即可
        static std::pair<int, std::string> WaitEitherSafePoint(std::string param, uint64_t timeout);

        // 相对左/右 pickup B 仅比 xyz（xy±200mm、z±50mm），判断回原点是否安全
        static bool IsSafeReturnOriginLeftPickupB(const hr::robot::RobotPose &pose);
        static bool IsSafeReturnOriginRightPickupB(const hr::robot::RobotPose &pose);
        // Action：读缓存位姿做上述判断；失败返回 HR_ROBOT_UNSAFE_RETURN_ORIGIN(212345699)
        static std::pair<int, std::string> CheckSafeReturnOriginLeftPickupB(std::string param, uint64_t timeout);
        static std::pair<int, std::string> CheckSafeReturnOriginRightPickupB(std::string param, uint64_t timeout);

        // 读取机械臂变量；param 为变量名（对应 RequestGetVariableValue.name）
        static std::pair<int, std::string> GetRobotVariable(std::string param, uint64_t timeout);

        // 设置机械臂变量；param 格式: name=value
        static std::pair<int, std::string> SetRobotVariable(std::string param, uint64_t timeout);

        // 清除已结束的活跃任务；Pending/Running 直接报错
        static std::pair<int, std::string> ClearRobotActiveTask(std::string param, uint64_t timeout);

    private:
        static std::pair<int, std::string> ExecuteByTaskId(int32_t task_id, uint64_t timeout);
        static std::pair<int, std::string> ExecuteWithPath(const std::string &task_key, const std::string &path,
                                                           uint64_t timeout);
        static std::pair<int, std::string> CheckByTaskId(int32_t task_id, uint64_t timeout);
        static std::pair<int, std::string> CheckDiArrayByTaskPath(const std::string &path);
        static std::pair<int, std::string> WaitByTaskId(int32_t task_id, uint64_t timeout);
        static std::pair<int, std::string> WaitSafePointByVariable(const std::string &variable_path,
                                                                  uint64_t timeout);
    };
}
