#include "hr_logger.hpp"
#include <vector>
#include <algorithm>
#include "hr_action_command.hpp"
#include "hr_action_robot.hpp"

namespace hr::action {
    // 静态成员定义
    std::unordered_map<std::string, ActionCommand::CmdFunc> ActionCommand::cmd_map;
    std::unordered_map<std::string, ActionCommand::CmdFunc> ActionCommand::feedback_map;
    std::shared_ptr<ActionSetPos> ActionCommand::action_instance_ptr;

    // 初始化函数映射
    int ActionCommand::Init(std::shared_ptr<ActionSetPos> instance_ptr) {
        if (instance_ptr == nullptr) {
            LERROR("ActionCommand::Init() - SetPosAction instance is null");
            return -1;
        }

        action_instance_ptr = instance_ptr;
        cmd_map.clear();
        feedback_map.clear();

        try {
            cmd_map["ResetAction"] = [](std::string param, uint64_t timeout) {
                return std::make_pair(0, std::string());
            };
            // 延时（timeout 即延时毫秒数）
            cmd_map["SleepMs"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->SleepMs(param, timeout);
            };
            // 顶盖机构原点
            cmd_map["ALeftTopCoverToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftTopCoverToOrigin(param, timeout);
            };
            cmd_map["BRightTopCoverToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightTopCoverToOrigin(param, timeout);
            };
            cmd_map["FrontBackClampToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->FrontBackClampToOrigin(param, timeout);
            };
            cmd_map["LeftClampToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->LeftClampToOrigin(param, timeout);
            };
            cmd_map["RightClampToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->RightClampToOrigin(param, timeout);
            };
            // 左顶盖机构位置
            cmd_map["ALeftTopCoverClose"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftTopCoverClose(param, timeout);
            };
            cmd_map["ALeftTopCoverToMiddle"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftTopCoverToMiddle(param, timeout);
            };
            cmd_map["ALeftUavFrontBackClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftUavFrontBackClamp(param, timeout);
            };
            cmd_map["ALeftUavLeftClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftUavLeftClamp(param, timeout);
            };
            cmd_map["ALeftUavRightClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftUavRightClamp(param, timeout);
            };
            cmd_map["AUavLeftClampRePush"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->AUavLeftClampRePush(param, timeout);
            };
            cmd_map["AUavRightClampRePush"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->AUavRightClampRePush(param, timeout);
            };
            // 右顶盖机构位置
            cmd_map["BRightTopCoverClose"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightTopCoverClose(param, timeout);
            };
            cmd_map["BRightTopCoverToMiddle"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightTopCoverToMiddle(param, timeout);
            };
            cmd_map["BRightUavFrontBackClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightUavFrontBackClamp(param, timeout);
            };
            cmd_map["BRightUavLeftClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightUavLeftClamp(param, timeout);
            };
            cmd_map["BRightUavRightClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightUavRightClamp(param, timeout);
            };
            cmd_map["BUavLeftClampRePush"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BUavLeftClampRePush(param, timeout);
            };
            cmd_map["BUavRightClampRePush"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BUavRightClampRePush(param, timeout);
            };
            // 升降机构原点
            cmd_map["ALeftPlatformToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftPlatformToOrigin(param, timeout);
            };
            cmd_map["BRightPlatformToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightPlatformToOrigin(param, timeout);
            };
            cmd_map["ALeftRetractBladeLifterToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftRetractBladeLifterToOrigin(param, timeout);
            };
            cmd_map["BRightRetractBladeLifterToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightRetractBladeLifterToOrigin(param, timeout);
            };
            cmd_map["ALeftRetractBladeRotateToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftRetractBladeRotateToOrigin(param, timeout);
            };
            cmd_map["BRightRetractBladeRotateToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightRetractBladeRotateToOrigin(param, timeout);
            };
            cmd_map["ALeftHookHandToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftHookHandToOrigin(param, timeout);
            };
            cmd_map["ARightHookHandToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ARightHookHandToOrigin(param, timeout);
            };
            cmd_map["BRightUavLeftHookHandToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightUavLeftHookHandToOrigin(param, timeout);
            };
            cmd_map["BRightUavRightHookHandToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightUavRightHookHandToOrigin(param, timeout);
            };
            // 左升降机构位置
            cmd_map["ALeftPlatformToTop"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftPlatformToTop(param, timeout);
            };
            cmd_map["ALeftPlatformToWaitUav"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftPlatformToWaitUav(param, timeout);
            };
            cmd_map["ALeftRetractBladeLifterUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftRetractBladeLifterUp(param, timeout);
            };
            cmd_map["ALeftRetractBladeRotateToRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftRetractBladeRotateToRotating(param, timeout);
            };
            cmd_map["ALeftRetractBladeLifterMidUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftRetractBladeLifterMidUp(param, timeout);
            };
            cmd_map["ALeftRetractBladeRotateToMidRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftRetractBladeRotateToMidRotating(param, timeout);
            };
            cmd_map["ALeftRetractBladeLifterFirstUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftRetractBladeLifterFirstUp(param, timeout);
            };
            cmd_map["ALeftRetractBladeRotateToFirstRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftRetractBladeRotateToFirstRotating(param, timeout);
            };
            cmd_map["ALeftUavLeftHookHandAction"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftUavLeftHookHandAction(param, timeout);
            };
            cmd_map["ALeftUavRightHookHandAction"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftUavRightHookHandAction(param, timeout);
            };
            // 右升降机构位置
            cmd_map["BRightPlatformToTop"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightPlatformToTop(param, timeout);
            };
            cmd_map["BRightPlatformToWaitUav"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightPlatformToWaitUav(param, timeout);
            };
            cmd_map["BRightRetractBladeLifterUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightRetractBladeLifterUp(param, timeout);
            };
            cmd_map["BRightRetractBladeRotateToRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightRetractBladeRotateToRotating(param, timeout);
            };
            cmd_map["BRightRetractBladeLifterMidUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightRetractBladeLifterMidUp(param, timeout);
            };
            cmd_map["BRightRetractBladeRotateToMidRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightRetractBladeRotateToMidRotating(param, timeout);
            };
            cmd_map["BRightRetractBladeLifterFirstUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightRetractBladeLifterFirstUp(param, timeout);
            };
            cmd_map["BRightRetractBladeRotateToFirstRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightRetractBladeRotateToFirstRotating(param, timeout);
            };
            cmd_map["BRightUavLeftHookHandAction"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightUavLeftHookHandAction(param, timeout);
            };
            cmd_map["BRightUavRightHookHandAction"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightUavRightHookHandAction(param, timeout);
            };
            // ========== 伺服失能 ==========
            cmd_map["ACoverformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ACoverformServoDisable(param, timeout);
            };
            cmd_map["BCoverformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BCoverformServoDisable(param, timeout);
            };
            cmd_map["FrontBackClampformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->FrontBackClampformServoDisable(param, timeout);
            };
            cmd_map["LeftClampformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->LeftClampformServoDisable(param, timeout);
            };
            cmd_map["RightClampformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->RightClampformServoDisable(param, timeout);
            };
            cmd_map["APlatformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->APlatformServoDisable(param, timeout);
            };
            cmd_map["ARetractBladeLifterformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ARetractBladeLifterformServoDisable(param, timeout);
            };
            cmd_map["ARetractBladeRotateformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ARetractBladeRotateformServoDisable(param, timeout);
            };
            cmd_map["ALeftHookHandformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ALeftHookHandformServoDisable(param, timeout);
            };
            cmd_map["ARightHookHandformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->ARightHookHandformServoDisable(param, timeout);
            };
            cmd_map["BPlatformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BPlatformServoDisable(param, timeout);
            };
            cmd_map["BRetractBladeLifterformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRetractBladeLifterformServoDisable(param, timeout);
            };
            cmd_map["BRetractBladeRotateformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRetractBladeRotateformServoDisable(param, timeout);
            };
            cmd_map["BLeftHookHandformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BLeftHookHandformServoDisable(param, timeout);
            };
            cmd_map["BRightHookHandformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BRightHookHandformServoDisable(param, timeout);
            };
            // 电池夹爪位置
            cmd_map["BatteryGripperToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BatteryGripperToOrigin(param, timeout);
            };
            cmd_map["BatteryGripperToNear"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BatteryGripperToNear(param, timeout);
            };
            cmd_map["BatteryGripperToHandleClose"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BatteryGripperToHandleClose(param, timeout);
            };
            cmd_map["BatteryGripperClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BatteryGripperClamp(param, timeout);
            };
            cmd_map["BatteryGripperformServoDisable"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->BatteryGripperformServoDisable(param, timeout);
            };
            // ========== Wait ==========
            // 等：顶盖机构原点
            cmd_map["WaitALeftTopCoverToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftTopCoverToOrigin(param, timeout);
            };
            cmd_map["WaitBRightTopCoverToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightTopCoverToOrigin(param, timeout);
            };
            cmd_map["WaitFrontBackClampToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitFrontBackClampToOrigin(param, timeout);
            };
            cmd_map["WaitLeftClampToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitLeftClampToOrigin(param, timeout);
            };
            cmd_map["WaitRightClampToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitRightClampToOrigin(param, timeout);
            };
            // 等：左顶盖机构位置
            cmd_map["WaitALeftTopCoverClose"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftTopCoverClose(param, timeout);
            };
            cmd_map["WaitALeftTopCoverToMiddle"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftTopCoverToMiddle(param, timeout);
            };
            cmd_map["WaitALeftUavFrontBackClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftUavFrontBackClamp(param, timeout);
            };
            cmd_map["WaitALeftUavLeftClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftUavLeftClamp(param, timeout);
            };
            cmd_map["WaitALeftClampIsInGripStrokeRange"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftClampIsInGripStrokeRange(param, timeout);
            };
            cmd_map["WaitALeftUavRightClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftUavRightClamp(param, timeout);
            };
            cmd_map["WaitAUavLeftClampRePush"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitAUavLeftClampRePush(param, timeout);
            };
            cmd_map["WaitAUavRightClampRePush"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitAUavRightClampRePush(param, timeout);
            };
            // 等：右顶盖机构位置
            cmd_map["WaitBRightTopCoverClose"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightTopCoverClose(param, timeout);
            };
            cmd_map["WaitBRightTopCoverToMiddle"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightTopCoverToMiddle(param, timeout);
            };
            cmd_map["WaitBRightUavFrontBackClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightUavFrontBackClamp(param, timeout);
            };
            cmd_map["WaitBRightUavLeftClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightUavLeftClamp(param, timeout);
            };
            cmd_map["WaitBRightUavRightClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightUavRightClamp(param, timeout);
            };
            cmd_map["WaitBRightClampIsInGripStrokeRange"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightClampIsInGripStrokeRange(param, timeout);
            };
            cmd_map["WaitBUavLeftClampRePush"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBUavLeftClampRePush(param, timeout);
            };
            cmd_map["WaitBUavRightClampRePush"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBUavRightClampRePush(param, timeout);
            };
            // 等：升降机构原点
            cmd_map["WaitALeftPlatformToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftPlatformToOrigin(param, timeout);
            };
            cmd_map["WaitBRightPlatformToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightPlatformToOrigin(param, timeout);
            };
            cmd_map["WaitALeftRetractBladeLifterToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftRetractBladeLifterToOrigin(param, timeout);
            };
            cmd_map["WaitBRightRetractBladeLifterToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightRetractBladeLifterToOrigin(param, timeout);
            };
            cmd_map["WaitALeftRetractBladeRotateToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftRetractBladeRotateToOrigin(param, timeout);
            };
            cmd_map["WaitBRightRetractBladeRotateToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightRetractBladeRotateToOrigin(param, timeout);
            };
            cmd_map["WaitALeftHookHandToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftHookHandToOrigin(param, timeout);
            };
            cmd_map["WaitARightHookHandToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitARightHookHandToOrigin(param, timeout);
            };
            cmd_map["WaitBRightUavLeftHookHandToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightUavLeftHookHandToOrigin(param, timeout);
            };
            cmd_map["WaitBRightUavRightHookHandToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightUavRightHookHandToOrigin(param, timeout);
            };
            // 等：左升降机构位置
            cmd_map["WaitAPlatformToWaitUavOrTop"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitAPlatformToWaitUavOrTop(param, timeout);
            };
            cmd_map["WaitALeftPlatformToTop"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftPlatformToTop(param, timeout);
            };
            cmd_map["WaitALeftPlatformToWaitUav"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftPlatformToWaitUav(param, timeout);
            };
            cmd_map["WaitALeftRetractBladeLifterUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftRetractBladeLifterUp(param, timeout);
            };
            cmd_map["WaitALeftRetractBladeRotateToRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftRetractBladeRotateToRotating(param, timeout);
            };
            cmd_map["WaitALeftRetractBladeLifterMidUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftRetractBladeLifterMidUp(param, timeout);
            };
            cmd_map["WaitALeftRetractBladeRotateToMidRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftRetractBladeRotateToMidRotating(param, timeout);
            };
            cmd_map["WaitALeftRetractBladeLifterFirstUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftRetractBladeLifterFirstUp(param, timeout);
            };
            cmd_map["WaitALeftRetractBladeRotateToFirstRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftRetractBladeRotateToFirstRotating(param, timeout);
            };
            cmd_map["WaitALeftUavLeftHookHandAction"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftUavLeftHookHandAction(param, timeout);
            };
            cmd_map["WaitALeftUavRightHookHandAction"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftUavRightHookHandAction(param, timeout);
            };
            // 等：右升降机构位置
            cmd_map["WaitBPlatformToWaitUavOrTop"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBPlatformToWaitUavOrTop(param, timeout);
            };
            cmd_map["WaitBRightPlatformToTop"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightPlatformToTop(param, timeout);
            };
            cmd_map["WaitBRightPlatformToWaitUav"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightPlatformToWaitUav(param, timeout);
            };
            cmd_map["WaitBRightRetractBladeLifterUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightRetractBladeLifterUp(param, timeout);
            };
            cmd_map["WaitBRightRetractBladeRotateToRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightRetractBladeRotateToRotating(param, timeout);
            };
            cmd_map["WaitBRightRetractBladeLifterMidUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightRetractBladeLifterMidUp(param, timeout);
            };
            cmd_map["WaitBRightRetractBladeRotateToMidRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightRetractBladeRotateToMidRotating(param, timeout);
            };
            cmd_map["WaitBRightRetractBladeLifterFirstUp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightRetractBladeLifterFirstUp(param, timeout);
            };
            cmd_map["WaitBRightRetractBladeRotateToFirstRotating"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightRetractBladeRotateToFirstRotating(param, timeout);
            };
            cmd_map["WaitBRightUavLeftHookHandAction"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightUavLeftHookHandAction(param, timeout);
            };
            cmd_map["WaitBRightUavRightHookHandAction"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBRightUavRightHookHandAction(param, timeout);
            };
            // 等：电池夹爪位置
            cmd_map["WaitBatteryGripperToOrigin"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBatteryGripperToOrigin(param, timeout);
            };
            cmd_map["WaitBatteryGripperToNear"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBatteryGripperToNear(param, timeout);
            };
            cmd_map["WaitBatteryGripperToHandleClose"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBatteryGripperToHandleClose(param, timeout);
            };
            cmd_map["WaitBatteryGripperClamp"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBatteryGripperClamp(param, timeout);
            };
            // ========== 等IO状态 ==========
            // 等IO：顶盖单元
            cmd_map["WaitTopCoverAOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitTopCoverAOriginFeedback(param, timeout);
            };
            cmd_map["WaitTopCoverBOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitTopCoverBOriginFeedback(param, timeout);
            };
            cmd_map["WaitFrontRearClampOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitFrontRearClampOriginFeedback(param, timeout);
            };
            cmd_map["WaitLeftClampOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitLeftClampOriginFeedback(param, timeout);
            };
            cmd_map["WaitRightClampOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitRightClampOriginFeedback(param, timeout);
            };
            // 等IO：无人机A升降平台单元
            cmd_map["WaitPlatformAOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitPlatformAOriginFeedback(param, timeout);
            };
            cmd_map["WaitRetractBladeLifterAOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitRetractBladeLifterAOriginFeedback(param, timeout);
            };
            cmd_map["WaitRetractBladeRotateAOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitRetractBladeRotateAOriginFeedback(param, timeout);
            };
            cmd_map["WaitALeftHookHandOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitALeftHookHandOriginFeedback(param, timeout);
            };
            cmd_map["WaitARightHookHandOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitARightHookHandOriginFeedback(param, timeout);
            };
            cmd_map["WaitHaveAUavFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitHaveAUavFeedback(param, timeout);
            };
            cmd_map["WaitNoHaveAUavFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitNoHaveAUavFeedback(param, timeout);
            };
            // 等IO：无人机B升降平台单元
            cmd_map["WaitPlatformBOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitPlatformBOriginFeedback(param, timeout);
            };
            cmd_map["WaitRetractBladeLifterBOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitRetractBladeLifterBOriginFeedback(param, timeout);
            };
            cmd_map["WaitRetractBladeRotateBOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitRetractBladeRotateBOriginFeedback(param, timeout);
            };
            cmd_map["WaitLeftHookHandBOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitLeftHookHandBOriginFeedback(param, timeout);
            };
            cmd_map["WaitRightHookHandBOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitRightHookHandBOriginFeedback(param, timeout);
            };
            cmd_map["WaitHaveBUavFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitHaveBUavFeedback(param, timeout);
            };
            cmd_map["WaitNoHaveBUavFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitNoHaveBUavFeedback(param, timeout);
            };
            // 等IO：电池夹爪单元
            cmd_map["WaitBatteryGripperOriginFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBatteryGripperOriginFeedback(param, timeout);
            };
            cmd_map["WaitBatteryGripperClampFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBatteryGripperClampFeedback(param, timeout);
            };
            cmd_map["WaitBatteryGripperNoClampFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitBatteryGripperNoClampFeedback(param, timeout);
            };
            cmd_map["WaitAircraftBattPoleDetectFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitAircraftBattPoleDetectFeedback(param, timeout);
            };
            cmd_map["WaitNoAircraftBattPoleDetectFeedback"] = [](std::string param, uint64_t timeout) {
                return action_instance_ptr->WaitNoAircraftBattPoleDetectFeedback(param, timeout);
            };

            // 机械臂（经本地 elibot_control ZMQ；路径来自 servo_config.yaml robot_tasks）
            cmd_map["CheckRobotTask1"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask1(param, timeout);
            };
            cmd_map["CheckRobotTask2"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask2(param, timeout);
            };
            cmd_map["CheckRobotTask3"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask3(param, timeout);
            };
            cmd_map["CheckRobotTask4"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask4(param, timeout);
            };
            cmd_map["CheckRobotTask5"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask5(param, timeout);
            };
            cmd_map["CheckRobotTask6"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask6(param, timeout);
            };
            cmd_map["CheckRobotTask7"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask7(param, timeout);
            };
            cmd_map["CheckRobotTask8"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask8(param, timeout);
            };
            cmd_map["CheckRobotTask9"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask9(param, timeout);
            };
            cmd_map["CheckRobotTask10"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask10(param, timeout);
            };
            cmd_map["CheckRobotTask11"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask11(param, timeout);
            };
            cmd_map["CheckRobotTask12"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask12(param, timeout);
            };
            cmd_map["CheckRobotTask13"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask13(param, timeout);
            };
            cmd_map["CheckRobotTask14"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask14(param, timeout);
            };
            cmd_map["CheckRobotTask15"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask15(param, timeout);
            };
            cmd_map["CheckRobotTask16"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask16(param, timeout);
            };
            cmd_map["CheckRobotTask17"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask17(param, timeout);
            };
            cmd_map["CheckRobotTask18"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask18(param, timeout);
            };
            cmd_map["CheckRobotTask19"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask19(param, timeout);
            };
            cmd_map["CheckRobotTask20"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask20(param, timeout);
            };
            cmd_map["CheckRobotTask21"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask21(param, timeout);
            };
            cmd_map["CheckRobotTask22"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask22(param, timeout);
            };
            cmd_map["CheckRobotTask23"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask23(param, timeout);
            };
            cmd_map["CheckRobotTask24"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask24(param, timeout);
            };
            cmd_map["CheckRobotTask25"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask25(param, timeout);
            };
            cmd_map["CheckRobotTask26"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask26(param, timeout);
            };
            cmd_map["CheckRobotTask27"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask27(param, timeout);
            };
            cmd_map["CheckRobotTask28"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask28(param, timeout);
            };
            cmd_map["CheckRobotTask29"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask29(param, timeout);
            };
            cmd_map["CheckRobotTask30"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask30(param, timeout);
            };
            cmd_map["CheckRobotTask31"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask31(param, timeout);
            };
            cmd_map["CheckRobotTask32"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask32(param, timeout);
            };
            cmd_map["CheckRobotTask33"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask33(param, timeout);
            };
            cmd_map["CheckRobotTask34"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask34(param, timeout);
            };
            cmd_map["CheckRobotTask35"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask35(param, timeout);
            };
            cmd_map["CheckRobotTask36"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask36(param, timeout);
            };
            cmd_map["CheckRobotTask37"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask37(param, timeout);
            };
            cmd_map["CheckRobotTask38"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask38(param, timeout);
            };
            cmd_map["CheckRobotTask39"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask39(param, timeout);
            };
            cmd_map["CheckRobotTask40"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask40(param, timeout);
            };
            cmd_map["CheckRobotTask41"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask41(param, timeout);
            };
            cmd_map["CheckRobotTask42"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask42(param, timeout);
            };
            cmd_map["CheckRobotTask43"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask43(param, timeout);
            };
            cmd_map["CheckRobotTask44"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask44(param, timeout);
            };
            cmd_map["CheckRobotTask45"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask45(param, timeout);
            };
            cmd_map["CheckRobotTask46"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask46(param, timeout);
            };
            cmd_map["CheckRobotTask47"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask47(param, timeout);
            };
            cmd_map["CheckRobotTask48"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask48(param, timeout);
            };
            cmd_map["CheckRobotTask49"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask49(param, timeout);
            };
            cmd_map["CheckRobotTask50"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask50(param, timeout);
            };
            cmd_map["CheckRobotTask51"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask51(param, timeout);
            };
            cmd_map["CheckRobotTask52"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask52(param, timeout);
            };
            cmd_map["CheckRobotTask53"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask53(param, timeout);
            };
            cmd_map["CheckRobotTask54"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask54(param, timeout);
            };
            cmd_map["CheckRobotTask55"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask55(param, timeout);
            };
            cmd_map["CheckRobotTask56"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask56(param, timeout);
            };
            cmd_map["CheckRobotTask57"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask57(param, timeout);
            };
            cmd_map["CheckRobotTask58"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask58(param, timeout);
            };
            cmd_map["CheckRobotTask59"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask59(param, timeout);
            };
            cmd_map["CheckRobotTask60"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask60(param, timeout);
            };
            cmd_map["CheckRobotTask61"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask61(param, timeout);
            };
            cmd_map["CheckRobotTask62"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask62(param, timeout);
            };
            cmd_map["CheckRobotTask63"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckRobotTask63(param, timeout);
            };
            cmd_map["ExecuteRobotTask1"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask1(param, timeout);
            };
            cmd_map["ExecuteRobotTask2"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask2(param, timeout);
            };
            cmd_map["ExecuteRobotTask3"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask3(param, timeout);
            };
            cmd_map["ExecuteRobotTask4"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask4(param, timeout);
            };
            cmd_map["ExecuteRobotTask5"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask5(param, timeout);
            };
            cmd_map["ExecuteRobotTask6"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask6(param, timeout);
            };
            cmd_map["ExecuteRobotTask7"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask7(param, timeout);
            };
            cmd_map["ExecuteRobotTask8"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask8(param, timeout);
            };
            cmd_map["ExecuteRobotTask9"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask9(param, timeout);
            };
            cmd_map["ExecuteRobotTask10"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask10(param, timeout);
            };
            cmd_map["ExecuteRobotTask11"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask11(param, timeout);
            };
            cmd_map["ExecuteRobotTask12"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask12(param, timeout);
            };
            cmd_map["ExecuteRobotTask13"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask13(param, timeout);
            };
            cmd_map["ExecuteRobotTask14"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask14(param, timeout);
            };
            cmd_map["ExecuteRobotTask15"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask15(param, timeout);
            };
            cmd_map["ExecuteRobotTask16"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask16(param, timeout);
            };
            cmd_map["ExecuteRobotTask17"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask17(param, timeout);
            };
            cmd_map["ExecuteRobotTask18"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask18(param, timeout);
            };
            cmd_map["ExecuteRobotTask19"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask19(param, timeout);
            };
            cmd_map["ExecuteRobotTask20"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask20(param, timeout);
            };
            cmd_map["ExecuteRobotTask21"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask21(param, timeout);
            };
            cmd_map["ExecuteRobotTask22"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask22(param, timeout);
            };
            cmd_map["ExecuteRobotTask23"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask23(param, timeout);
            };
            cmd_map["ExecuteRobotTask24"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask24(param, timeout);
            };
            cmd_map["ExecuteRobotTask25"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask25(param, timeout);
            };
            cmd_map["ExecuteRobotTask26"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask26(param, timeout);
            };
            cmd_map["ExecuteRobotTask27"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask27(param, timeout);
            };
            cmd_map["ExecuteRobotTask28"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask28(param, timeout);
            };
            cmd_map["ExecuteRobotTask29"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask29(param, timeout);
            };
            cmd_map["ExecuteRobotTask30"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask30(param, timeout);
            };
            cmd_map["ExecuteRobotTask31"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask31(param, timeout);
            };
            cmd_map["ExecuteRobotTask32"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask32(param, timeout);
            };
            cmd_map["ExecuteRobotTask33"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask33(param, timeout);
            };
            cmd_map["ExecuteRobotTask34"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask34(param, timeout);
            };
            cmd_map["ExecuteRobotTask35"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask35(param, timeout);
            };
            cmd_map["ExecuteRobotTask36"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask36(param, timeout);
            };
            cmd_map["ExecuteRobotTask37"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask37(param, timeout);
            };
            cmd_map["ExecuteRobotTask38"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask38(param, timeout);
            };
            cmd_map["ExecuteRobotTask39"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask39(param, timeout);
            };
            cmd_map["ExecuteRobotTask40"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask40(param, timeout);
            };
            cmd_map["ExecuteRobotTask41"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask41(param, timeout);
            };
            cmd_map["ExecuteRobotTask42"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask42(param, timeout);
            };
            cmd_map["ExecuteRobotTask43"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask43(param, timeout);
            };
            cmd_map["ExecuteRobotTask44"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask44(param, timeout);
            };
            cmd_map["ExecuteRobotTask45"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask45(param, timeout);
            };
            cmd_map["ExecuteRobotTask46"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask46(param, timeout);
            };
            cmd_map["ExecuteRobotTask47"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask47(param, timeout);
            };
            cmd_map["ExecuteRobotTask48"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask48(param, timeout);
            };
            cmd_map["ExecuteRobotTask49"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask49(param, timeout);
            };
            cmd_map["ExecuteRobotTask50"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask50(param, timeout);
            };
            cmd_map["ExecuteRobotTask51"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask51(param, timeout);
            };
            cmd_map["ExecuteRobotTask52"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask52(param, timeout);
            };
            cmd_map["ExecuteRobotTask53"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask53(param, timeout);
            };
            cmd_map["ExecuteRobotTask54"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask54(param, timeout);
            };
            cmd_map["ExecuteRobotTask55"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask55(param, timeout);
            };
            cmd_map["ExecuteRobotTask56"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask56(param, timeout);
            };
            cmd_map["ExecuteRobotTask57"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask57(param, timeout);
            };
            cmd_map["ExecuteRobotTask58"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask58(param, timeout);
            };
            cmd_map["ExecuteRobotTask59"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask59(param, timeout);
            };
            cmd_map["ExecuteRobotTask60"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask60(param, timeout);
            };
            cmd_map["ExecuteRobotTask61"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask61(param, timeout);
            };
            cmd_map["ExecuteRobotTask62"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask62(param, timeout);
            };
            cmd_map["ExecuteRobotTask63"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ExecuteRobotTask63(param, timeout);
            };
            cmd_map["WaitRobotTask1"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask1(param, timeout);
            };
            cmd_map["WaitRobotTask2"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask2(param, timeout);
            };
            cmd_map["WaitRobotTask3"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask3(param, timeout);
            };
            cmd_map["WaitRobotTask4"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask4(param, timeout);
            };
            cmd_map["WaitRobotTask5"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask5(param, timeout);
            };
            cmd_map["WaitRobotTask6"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask6(param, timeout);
            };
            cmd_map["WaitRobotTask7"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask7(param, timeout);
            };
            cmd_map["WaitRobotTask8"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask8(param, timeout);
            };
            cmd_map["WaitRobotTask9"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask9(param, timeout);
            };
            cmd_map["WaitRobotTask10"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask10(param, timeout);
            };
            cmd_map["WaitRobotTask11"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask11(param, timeout);
            };
            cmd_map["WaitRobotTask12"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask12(param, timeout);
            };
            cmd_map["WaitRobotTask13"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask13(param, timeout);
            };
            cmd_map["WaitRobotTask14"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask14(param, timeout);
            };
            cmd_map["WaitRobotTask15"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask15(param, timeout);
            };
            cmd_map["WaitRobotTask16"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask16(param, timeout);
            };
            cmd_map["WaitRobotTask17"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask17(param, timeout);
            };
            cmd_map["WaitRobotTask18"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask18(param, timeout);
            };
            cmd_map["WaitRobotTask19"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask19(param, timeout);
            };
            cmd_map["WaitRobotTask20"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask20(param, timeout);
            };
            cmd_map["WaitRobotTask21"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask21(param, timeout);
            };
            cmd_map["WaitRobotTask22"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask22(param, timeout);
            };
            cmd_map["WaitRobotTask23"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask23(param, timeout);
            };
            cmd_map["WaitRobotTask24"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask24(param, timeout);
            };
            cmd_map["WaitRobotTask25"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask25(param, timeout);
            };
            cmd_map["WaitRobotTask26"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask26(param, timeout);
            };
            cmd_map["WaitRobotTask27"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask27(param, timeout);
            };
            cmd_map["WaitRobotTask28"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask28(param, timeout);
            };
            cmd_map["WaitRobotTask29"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask29(param, timeout);
            };
            cmd_map["WaitRobotTask30"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask30(param, timeout);
            };
            cmd_map["WaitRobotTask31"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask31(param, timeout);
            };
            cmd_map["WaitRobotTask32"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask32(param, timeout);
            };
            cmd_map["WaitRobotTask33"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask33(param, timeout);
            };
            cmd_map["WaitRobotTask34"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask34(param, timeout);
            };
            cmd_map["WaitRobotTask35"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask35(param, timeout);
            };
            cmd_map["WaitRobotTask36"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask36(param, timeout);
            };
            cmd_map["WaitRobotTask37"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask37(param, timeout);
            };
            cmd_map["WaitRobotTask38"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask38(param, timeout);
            };
            cmd_map["WaitRobotTask39"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask39(param, timeout);
            };
            cmd_map["WaitRobotTask40"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask40(param, timeout);
            };
            cmd_map["WaitRobotTask41"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask41(param, timeout);
            };
            cmd_map["WaitRobotTask42"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask42(param, timeout);
            };
            cmd_map["WaitRobotTask43"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask43(param, timeout);
            };
            cmd_map["WaitRobotTask44"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask44(param, timeout);
            };
            cmd_map["WaitRobotTask45"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask45(param, timeout);
            };
            cmd_map["WaitRobotTask46"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask46(param, timeout);
            };
            cmd_map["WaitRobotTask47"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask47(param, timeout);
            };
            cmd_map["WaitRobotTask48"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask48(param, timeout);
            };
            cmd_map["WaitRobotTask49"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask49(param, timeout);
            };
            cmd_map["WaitRobotTask50"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask50(param, timeout);
            };
            cmd_map["WaitRobotTask51"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask51(param, timeout);
            };
            cmd_map["WaitRobotTask52"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask52(param, timeout);
            };
            cmd_map["WaitRobotTask53"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask53(param, timeout);
            };
            cmd_map["WaitRobotTask54"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask54(param, timeout);
            };
            cmd_map["WaitRobotTask55"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask55(param, timeout);
            };
            cmd_map["WaitRobotTask56"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask56(param, timeout);
            };
            cmd_map["WaitRobotTask57"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask57(param, timeout);
            };
            cmd_map["WaitRobotTask58"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask58(param, timeout);
            };
            cmd_map["WaitRobotTask59"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask59(param, timeout);
            };
            cmd_map["WaitRobotTask60"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask60(param, timeout);
            };
            cmd_map["WaitRobotTask61"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask61(param, timeout);
            };
            cmd_map["WaitRobotTask62"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask62(param, timeout);
            };
            cmd_map["WaitRobotTask63"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTask63(param, timeout);
            };
            cmd_map["WaitRobotTaskIdle"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRobotTaskIdle(param, timeout);
            };
            cmd_map["WaitLeftSafePoint"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitLeftSafePoint(param, timeout);
            };
            cmd_map["WaitRightSafePoint"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitRightSafePoint(param, timeout);
            };
            cmd_map["WaitEitherSafePoint"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::WaitEitherSafePoint(param, timeout);
            };
            cmd_map["CheckSafeReturnOriginLeftPickupB"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckSafeReturnOriginLeftPickupB(param, timeout);
            };
            cmd_map["CheckSafeReturnOriginRightPickupB"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::CheckSafeReturnOriginRightPickupB(param, timeout);
            };
            cmd_map["GetRobotVariable"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::GetRobotVariable(param, timeout);
            };
            cmd_map["SetRobotVariable"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::SetRobotVariable(param, timeout);
            };
            cmd_map["ClearRobotActiveTask"] = [](std::string param, uint64_t timeout) {
                return ActionRobot::ClearRobotActiveTask(param, timeout);
            };

            LINFO("ActionCommand::Init() - 成功初始化 {} 个动作命令", cmd_map.size());
            return 0;
        } catch (const std::exception &e) {
            LERROR("ActionCommand::Init() - 初始化失败: {}", e.what());
            cmd_map.clear();
            return -2;
        }
    }

    // 调用指定的命令
    std::pair<int, std::string> ActionCommand::CallCmd(const std::string &name, const std::string &param,
                                                       uint64_t timeout) {
        return cmd_map.at(name)(param, timeout);
    }

    // 调用指定的命令
    std::pair<int, std::string> ActionCommand::CallLimit(const std::string &name, const std::string &param,
                                                         uint64_t timeout) {
        return feedback_map.at(name)(param, timeout);
    }

    // 获取所有可用命令列表
    std::vector<std::string> ActionCommand::GetAvailableCommands() {
        std::vector<std::string> commands;
        commands.reserve(cmd_map.size());
        for (const auto &pair: cmd_map) {
            commands.push_back(pair.first);
        }
        std::sort(commands.begin(), commands.end());
        return commands;
    }

    // 获取所有可用反馈列表
    std::vector<std::string> ActionCommand::GetAvailableFeedbacks() {
        std::vector<std::string> commands;
        commands.reserve(feedback_map.size());
        for (const auto &pair: feedback_map) {
            commands.push_back(pair.first);
        }
        std::sort(commands.begin(), commands.end());
        return commands;
    }

    // 检查命令是否存在
    bool ActionCommand::HasCommand(const std::string &name) {
        return cmd_map.find(name) != cmd_map.end();
    }

    // 检查反馈是否存在
    bool ActionCommand::HasFeedback(const std::string &name) {
        return feedback_map.find(name) != feedback_map.end();
    }
} // namespace hr::action
