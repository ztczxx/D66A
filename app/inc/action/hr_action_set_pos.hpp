#pragma once

#include <cstdint>
#include <unordered_map>
#include <string>
#include <functional>
#include <vector>
#include "hr_servo_util.hpp"
#include "hr_servo_config_config.hpp"
#include "hr_device.hpp"
#include <hr_store.hpp>

namespace hr::action
{
    class ActionSetPos
    {
    private:
        int signal = 0;
        const hr::config::ServoConfig::UavConfig uav_config_;

    public:
        ActionSetPos(std::shared_ptr<hr::config::ServoConfig> servo_config) : uav_config_(servo_config->GetUavConfig())
        {}

        // ========== 顶盖机构原点 ==========
        // 左仓门顶盖回原点
        std::pair<int, std::string> ALeftTopCoverToOrigin(std::string param, uint64_t timeout) const;

        // 右仓门顶盖回原点
        std::pair<int, std::string> BRightTopCoverToOrigin(std::string param, uint64_t timeout) const;

        // 前后井字夹回原点
        std::pair<int, std::string> FrontBackClampToOrigin(std::string param, uint64_t timeout) const;

        // 左井字夹回原点
        std::pair<int, std::string> LeftClampToOrigin(std::string param, uint64_t timeout) const;

        // 右井字夹回原点
        std::pair<int, std::string> RightClampToOrigin(std::string param, uint64_t timeout) const;

        // ========== 左顶盖机构位置 ==========
        // 左仓门顶盖关闭
        std::pair<int, std::string> ALeftTopCoverClose(std::string param, uint64_t timeout) const;

        // 左仓门顶盖到中间位置
        std::pair<int, std::string> ALeftTopCoverToMiddle(std::string param, uint64_t timeout) const;

        // 左飞机前后井字夹夹持
        std::pair<int, std::string> ALeftUavFrontBackClamp(std::string param, uint64_t timeout) const;

        // 左飞机左井字夹夹持
        std::pair<int, std::string> ALeftUavLeftClamp(std::string param, uint64_t timeout) const;

        // 左飞机右井字夹夹持
        std::pair<int, std::string> ALeftUavRightClamp(std::string param, uint64_t timeout) const;

        // 左飞机左井字夹复推
        std::pair<int, std::string> AUavLeftClampRePush(std::string param, uint64_t timeout) const;

        // 左飞机右井字夹复推
        std::pair<int, std::string> AUavRightClampRePush(std::string param, uint64_t timeout) const;

        // ========== 右顶盖机构位置 ==========
        // 右仓门顶盖关闭
        std::pair<int, std::string> BRightTopCoverClose(std::string param, uint64_t timeout) const;

        // 右仓门顶盖到中间位置
        std::pair<int, std::string> BRightTopCoverToMiddle(std::string param, uint64_t timeout) const;

        // 右飞机前后井字夹夹持
        std::pair<int, std::string> BRightUavFrontBackClamp(std::string param, uint64_t timeout) const;

        // 右飞机左井字夹夹持
        std::pair<int, std::string> BRightUavLeftClamp(std::string param, uint64_t timeout) const;

        // 右飞机右井字夹夹持
        std::pair<int, std::string> BRightUavRightClamp(std::string param, uint64_t timeout) const;

        // 右飞机左井字夹复推
        std::pair<int, std::string> BUavLeftClampRePush(std::string param, uint64_t timeout) const;

        // 右飞机右井字夹复推
        std::pair<int, std::string> BUavRightClampRePush(std::string param, uint64_t timeout) const;

        // ========== 升降机构原点 ==========
        // 左升降平台回原点
        std::pair<int, std::string> ALeftPlatformToOrigin(std::string param, uint64_t timeout) const;

        // 右升降平台回原点
        std::pair<int, std::string> BRightPlatformToOrigin(std::string param, uint64_t timeout) const;

        // 左收桨叶升降回原点
        std::pair<int, std::string> ALeftRetractBladeLifterToOrigin(std::string param, uint64_t timeout) const;

        // 右收桨叶升降回原点
        std::pair<int, std::string> BRightRetractBladeLifterToOrigin(std::string param, uint64_t timeout) const;

        // 左收桨叶旋转回原点
        std::pair<int, std::string> ALeftRetractBladeRotateToOrigin(std::string param, uint64_t timeout) const;

        // 右收桨叶旋转回原点
        std::pair<int, std::string> BRightRetractBladeRotateToOrigin(std::string param, uint64_t timeout) const;

        // 无人机A前勾手回原点
        std::pair<int, std::string> ALeftHookHandToOrigin(std::string param, uint64_t timeout) const;

        // 无人机A后勾手回原点
        std::pair<int, std::string> ARightHookHandToOrigin(std::string param, uint64_t timeout) const;

        // 无人机B前勾手回原点
        std::pair<int, std::string> BRightUavLeftHookHandToOrigin(std::string param, uint64_t timeout) const;

        // 无人机B后勾手回原点
        std::pair<int, std::string> BRightUavRightHookHandToOrigin(std::string param, uint64_t timeout) const;

        // ========== 左升降机构位置 ==========
        // 左升降平台到收桨叶位置
        std::pair<int, std::string> ALeftPlatformToTop(std::string param, uint64_t timeout) const;

        // 左升降平台到接机位置
        std::pair<int, std::string> ALeftPlatformToWaitUav(std::string param, uint64_t timeout) const;

        // 左收桨叶升降到最高点位置
        std::pair<int, std::string> ALeftRetractBladeLifterUp(std::string param, uint64_t timeout) const;

        // 左收桨叶旋转到收桨位置
        std::pair<int, std::string> ALeftRetractBladeRotateToRotating(std::string param, uint64_t timeout) const;

        // 左收桨叶升降到中间位置
        std::pair<int, std::string> ALeftRetractBladeLifterMidUp(std::string param, uint64_t timeout) const;

        // 左收桨叶旋转到中间位置
        std::pair<int, std::string> ALeftRetractBladeRotateToMidRotating(std::string param, uint64_t timeout) const;

        // 左收桨叶升降到首次升起位置
        std::pair<int, std::string> ALeftRetractBladeLifterFirstUp(std::string param, uint64_t timeout) const;

        // 左收桨叶旋转首次旋转位置
        std::pair<int, std::string> ALeftRetractBladeRotateToFirstRotating(std::string param, uint64_t timeout) const;

        // 无人机A前勾手勾住
        std::pair<int, std::string> ALeftUavLeftHookHandAction(std::string param, uint64_t timeout) const;

        // 无人机A后勾手勾住
        std::pair<int, std::string> ALeftUavRightHookHandAction(std::string param, uint64_t timeout) const;

        // ========== 右升降机构位置 ==========
        // 右升降平台到收桨叶位置
        std::pair<int, std::string> BRightPlatformToTop(std::string param, uint64_t timeout) const;

        // 右升降平台到接机位置
        std::pair<int, std::string> BRightPlatformToWaitUav(std::string param, uint64_t timeout) const;

        // 右收桨叶升降到最高点位置
        std::pair<int, std::string> BRightRetractBladeLifterUp(std::string param, uint64_t timeout) const;

        // 右收桨叶旋转到收桨位置
        std::pair<int, std::string> BRightRetractBladeRotateToRotating(std::string param, uint64_t timeout) const;

        // 右收桨叶升降到中间位置
        std::pair<int, std::string> BRightRetractBladeLifterMidUp(std::string param, uint64_t timeout) const;

        // 右收桨叶旋转到中间位置
        std::pair<int, std::string> BRightRetractBladeRotateToMidRotating(std::string param, uint64_t timeout) const;

        // 右收桨叶升降到首次升起位置
        std::pair<int, std::string> BRightRetractBladeLifterFirstUp(std::string param, uint64_t timeout) const;

        // 右收桨叶旋转首次旋转位置
        std::pair<int, std::string> BRightRetractBladeRotateToFirstRotating(std::string param, uint64_t timeout) const;

        // 无人机B前勾手勾住
        std::pair<int, std::string> BRightUavLeftHookHandAction(std::string param, uint64_t timeout) const;

        // 无人机B后勾手勾住
        std::pair<int, std::string> BRightUavRightHookHandAction(std::string param, uint64_t timeout) const;

        // ========== 电池夹爪位置 ==========
        // 电池夹爪回原点（张开即原点，走位置）
        std::pair<int, std::string> BatteryGripperToOrigin(std::string param, uint64_t timeout) const;

        // 电池夹爪到电池附近（走位置）
        std::pair<int, std::string> BatteryGripperToNear(std::string param, uint64_t timeout) const;

        // 电池夹爪到关卡扣闭合点（走位置）
        std::pair<int, std::string> BatteryGripperToHandleClose(std::string param, uint64_t timeout) const;

        // 电池夹爪夹紧电池（走力矩）
        std::pair<int, std::string> BatteryGripperClamp(std::string param, uint64_t timeout) const;

        //  延时
        std::pair<int, std::string> SleepMs(std::string param, uint64_t timeout);

        // ========== 伺服失能（每电机一个，顺序与 *_id 一致） ==========
        // 左顶盖伺服失能
        std::pair<int, std::string> ACoverformServoDisable(std::string param, uint64_t timeout) const;

        // 右顶盖伺服失能
        std::pair<int, std::string> BCoverformServoDisable(std::string param, uint64_t timeout) const;

        // 前后夹伺服失能
        std::pair<int, std::string> FrontBackClampformServoDisable(std::string param, uint64_t timeout) const;

        // 左夹伺服失能
        std::pair<int, std::string> LeftClampformServoDisable(std::string param, uint64_t timeout) const;

        // 右夹伺服失能
        std::pair<int, std::string> RightClampformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机A平台升降伺服失能
        std::pair<int, std::string> APlatformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机A拨桨升降伺服失能
        std::pair<int, std::string> ARetractBladeLifterformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机A拨桨旋转伺服失能
        std::pair<int, std::string> ARetractBladeRotateformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机A前勾手伺服失能
        std::pair<int, std::string> ALeftHookHandformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机A后勾手伺服失能
        std::pair<int, std::string> ARightHookHandformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机B平台升降伺服失能
        std::pair<int, std::string> BPlatformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机B拨桨升降伺服失能
        std::pair<int, std::string> BRetractBladeLifterformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机B拨桨旋转伺服失能
        std::pair<int, std::string> BRetractBladeRotateformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机B前勾手伺服失能
        std::pair<int, std::string> BLeftHookHandformServoDisable(std::string param, uint64_t timeout) const;

        // 无人机B后勾手伺服失能
        std::pair<int, std::string> BRightHookHandformServoDisable(std::string param, uint64_t timeout) const;

        // 电池夹爪伺服失能（失能后抱闸自动抱紧）
        std::pair<int, std::string> BatteryGripperformServoDisable(std::string param, uint64_t timeout) const;


        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        // ========== 等：顶盖机构原点 ==========
        // 等左仓门顶盖回原点
        std::pair<int, std::string> WaitALeftTopCoverToOrigin(std::string param, uint64_t timeout) const;

        // 等右仓门顶盖回原点
        std::pair<int, std::string> WaitBRightTopCoverToOrigin(std::string param, uint64_t timeout) const;

        // 等前后井字夹回原点
        std::pair<int, std::string> WaitFrontBackClampToOrigin(std::string param, uint64_t timeout) const;

        // 等左井字夹回原点
        std::pair<int, std::string> WaitLeftClampToOrigin(std::string param, uint64_t timeout) const;

        // 等右井字夹回原点
        std::pair<int, std::string> WaitRightClampToOrigin(std::string param, uint64_t timeout) const;

        // ========== 等：左顶盖机构位置 ==========
        // 等左仓门顶盖关闭
        std::pair<int, std::string> WaitALeftTopCoverClose(std::string param, uint64_t timeout) const;

        // 等左仓门顶盖到中间位置
        std::pair<int, std::string> WaitALeftTopCoverToMiddle(std::string param, uint64_t timeout) const;

        // 等左飞机前后井字夹夹持
        std::pair<int, std::string> WaitALeftUavFrontBackClamp(std::string param, uint64_t timeout) const;

        // 等左飞机左井字夹夹持
        std::pair<int, std::string> WaitALeftUavLeftClamp(std::string param, uint64_t timeout) const;

        // 等左飞机左井字夹在正常夹持行程范围内
        std::pair<int, std::string> WaitALeftClampIsInGripStrokeRange(std::string param, uint64_t timeout) const;

        // 等左飞机右井字夹夹持
        std::pair<int, std::string> WaitALeftUavRightClamp(std::string param, uint64_t timeout) const;

        // 等左飞机左井字夹复推
        std::pair<int, std::string> WaitAUavLeftClampRePush(std::string param, uint64_t timeout) const;

        // 等左飞机右井字夹复推
        std::pair<int, std::string> WaitAUavRightClampRePush(std::string param, uint64_t timeout) const;

        // ========== 等：右顶盖机构位置 ==========
        // 等右仓门顶盖关闭
        std::pair<int, std::string> WaitBRightTopCoverClose(std::string param, uint64_t timeout) const;

        // 等右仓门顶盖到中间位置
        std::pair<int, std::string> WaitBRightTopCoverToMiddle(std::string param, uint64_t timeout) const;

        // 等右飞机前后井字夹夹持
        std::pair<int, std::string> WaitBRightUavFrontBackClamp(std::string param, uint64_t timeout) const;

        // 等右飞机左井字夹夹持
        std::pair<int, std::string> WaitBRightUavLeftClamp(std::string param, uint64_t timeout) const;

        // 等右飞机右井字夹夹持
        std::pair<int, std::string> WaitBRightUavRightClamp(std::string param, uint64_t timeout) const;

        // 等右飞机右井字夹在正常夹持行程范围内
        std::pair<int, std::string> WaitBRightClampIsInGripStrokeRange(std::string param, uint64_t timeout) const;

        // 等右飞机左井字夹复推
        std::pair<int, std::string> WaitBUavLeftClampRePush(std::string param, uint64_t timeout) const;

        // 等右飞机右井字夹复推
        std::pair<int, std::string> WaitBUavRightClampRePush(std::string param, uint64_t timeout) const;

        // ========== 等：升降机构原点 ==========
        // 等左升降平台回原点
        std::pair<int, std::string> WaitALeftPlatformToOrigin(std::string param, uint64_t timeout) const;

        // 等右升降平台回原点
        std::pair<int, std::string> WaitBRightPlatformToOrigin(std::string param, uint64_t timeout) const;

        // 等左收桨叶升降回原点
        std::pair<int, std::string> WaitALeftRetractBladeLifterToOrigin(std::string param, uint64_t timeout) const;

        // 等右收桨叶升降回原点
        std::pair<int, std::string> WaitBRightRetractBladeLifterToOrigin(std::string param, uint64_t timeout) const;

        // 等左收桨叶旋转回原点
        std::pair<int, std::string> WaitALeftRetractBladeRotateToOrigin(std::string param, uint64_t timeout) const;

        // 等右收桨叶旋转回原点
        std::pair<int, std::string> WaitBRightRetractBladeRotateToOrigin(std::string param, uint64_t timeout) const;

        // 等无人机A前勾手回原点
        std::pair<int, std::string> WaitALeftHookHandToOrigin(std::string param, uint64_t timeout) const;

        // 等无人机A后勾手回原点
        std::pair<int, std::string> WaitARightHookHandToOrigin(std::string param, uint64_t timeout) const;

        // 等无人机B前勾手回原点
        std::pair<int, std::string> WaitBRightUavLeftHookHandToOrigin(std::string param, uint64_t timeout) const;

        // 等无人机B后勾手回原点
        std::pair<int, std::string> WaitBRightUavRightHookHandToOrigin(std::string param, uint64_t timeout) const;

        // ========== 等：左升降机构位置 ==========
        // 等左升降平台到收桨叶位置
        std::pair<int, std::string> WaitALeftPlatformToTop(std::string param, uint64_t timeout) const;

        // 等左升降平台到接机位置
        std::pair<int, std::string> WaitALeftPlatformToWaitUav(std::string param, uint64_t timeout) const;

        // 等左收桨叶升降到最高点位置
        std::pair<int, std::string> WaitALeftRetractBladeLifterUp(std::string param, uint64_t timeout) const;

        // 等左收桨叶旋转到收桨位置
        std::pair<int, std::string> WaitALeftRetractBladeRotateToRotating(std::string param, uint64_t timeout) const;

        // 等左收桨叶升降到中间位置
        std::pair<int, std::string> WaitALeftRetractBladeLifterMidUp(std::string param, uint64_t timeout) const;

        // 等左收桨叶旋转到中间位置
        std::pair<int, std::string> WaitALeftRetractBladeRotateToMidRotating(std::string param, uint64_t timeout) const;

        // 等左收桨叶升降到首次升起位置
        std::pair<int, std::string> WaitALeftRetractBladeLifterFirstUp(std::string param, uint64_t timeout) const;

        // 等左收桨叶旋转首次旋转位置
        std::pair<int, std::string> WaitALeftRetractBladeRotateToFirstRotating(std::string param, uint64_t timeout) const;

        // 等无人机A前勾手勾住
        std::pair<int, std::string> WaitALeftUavLeftHookHandAction(std::string param, uint64_t timeout) const;

        // 等无人机A后勾手勾住
        std::pair<int, std::string> WaitALeftUavRightHookHandAction(std::string param, uint64_t timeout) const;

        // ========== 等：右升降机构位置 ==========
        // 等右升降平台到收桨叶位置
        std::pair<int, std::string> WaitBRightPlatformToTop(std::string param, uint64_t timeout) const;

        // 等右升降平台到接机位置
        std::pair<int, std::string> WaitBRightPlatformToWaitUav(std::string param, uint64_t timeout) const;

        // 等右收桨叶升降到最高点位置
        std::pair<int, std::string> WaitBRightRetractBladeLifterUp(std::string param, uint64_t timeout) const;

        // 等右收桨叶旋转到收桨位置
        std::pair<int, std::string> WaitBRightRetractBladeRotateToRotating(std::string param, uint64_t timeout) const;

        // 等右收桨叶升降到中间位置
        std::pair<int, std::string> WaitBRightRetractBladeLifterMidUp(std::string param, uint64_t timeout) const;

        // 等右收桨叶旋转到中间位置
        std::pair<int, std::string> WaitBRightRetractBladeRotateToMidRotating(std::string param, uint64_t timeout) const;

        // 等右收桨叶升降到首次升起位置
        std::pair<int, std::string> WaitBRightRetractBladeLifterFirstUp(std::string param, uint64_t timeout) const;

        // 等右收桨叶旋转首次旋转位置
        std::pair<int, std::string> WaitBRightRetractBladeRotateToFirstRotating(std::string param, uint64_t timeout) const;

        // 等无人机B前勾手勾住
        std::pair<int, std::string> WaitBRightUavLeftHookHandAction(std::string param, uint64_t timeout) const;

        // 等无人机B后勾手勾住
        std::pair<int, std::string> WaitBRightUavRightHookHandAction(std::string param, uint64_t timeout) const;

        // ========== 等：电池夹爪位置 ==========
        // 等电池夹爪回原点（张开即原点，走位置）
        std::pair<int, std::string> WaitBatteryGripperToOrigin(std::string param, uint64_t timeout) const;

        // 等电池夹爪到电池附近（走位置）
        std::pair<int, std::string> WaitBatteryGripperToNear(std::string param, uint64_t timeout) const;

        // 等电池夹爪到关卡扣闭合点（走位置）
        std::pair<int, std::string> WaitBatteryGripperToHandleClose(std::string param, uint64_t timeout) const;

        // 等电池夹爪夹紧电池（走力矩）
        std::pair<int, std::string> WaitBatteryGripperClamp(std::string param, uint64_t timeout) const;

        // 左平台是否在接机或收桨叶位置？
        std::pair<int, std::string> WaitAPlatformToWaitUavOrTop(std::string param, uint64_t timeout) const;

        // 右平台是否在接机或收桨叶位置？
        std::pair<int, std::string> WaitBPlatformToWaitUavOrTop(std::string param, uint64_t timeout) const;

        ////////////////////////////////////////////////////////////////////////////////////////////////////////////////////////
        // ========== 等IO：顶盖单元 ==========
        // 等左顶盖原点反馈
        std::pair<int, std::string> WaitTopCoverAOriginFeedback(std::string param, uint64_t timeout) const;

        // 等右顶盖原点反馈
        std::pair<int, std::string> WaitTopCoverBOriginFeedback(std::string param, uint64_t timeout) const;

        // 等前后井字夹原点反馈
        std::pair<int, std::string> WaitFrontRearClampOriginFeedback(std::string param, uint64_t timeout) const;

        // 等左井字夹原点反馈
        std::pair<int, std::string> WaitLeftClampOriginFeedback(std::string param, uint64_t timeout) const;

        // 等右井字夹原点反馈
        std::pair<int, std::string> WaitRightClampOriginFeedback(std::string param, uint64_t timeout) const;

        // ========== 等IO：无人机A升降平台单元 ==========
        // 等左升降平台原点反馈
        std::pair<int, std::string> WaitPlatformAOriginFeedback(std::string param, uint64_t timeout) const;

        // 等无人机A收桨叶升降伺服原点反馈
        std::pair<int, std::string> WaitRetractBladeLifterAOriginFeedback(std::string param, uint64_t timeout) const;

        // 等无人机A收桨叶旋转伺服原点反馈
        std::pair<int, std::string> WaitRetractBladeRotateAOriginFeedback(std::string param, uint64_t timeout) const;

        // 等无人机A前勾手原点反馈
        std::pair<int, std::string> WaitALeftHookHandOriginFeedback(std::string param, uint64_t timeout) const;

        // 等无人机A后勾手原点反馈
        std::pair<int, std::string> WaitARightHookHandOriginFeedback(std::string param, uint64_t timeout) const;

        // 等平台有无人机A反馈
        std::pair<int, std::string> WaitHaveAUavFeedback(std::string param, uint64_t timeout) const;

        // 等平台无无人机A反馈
        std::pair<int, std::string> WaitNoHaveAUavFeedback(std::string param, uint64_t timeout) const;

        // ========== 等IO：无人机B升降平台单元 ==========
        // 等右升降平台原点反馈
        std::pair<int, std::string> WaitPlatformBOriginFeedback(std::string param, uint64_t timeout) const;

        // 等无人机B收桨叶升降伺服原点反馈
        std::pair<int, std::string> WaitRetractBladeLifterBOriginFeedback(std::string param, uint64_t timeout) const;

        // 等无人机B收桨叶旋转伺服原点反馈
        std::pair<int, std::string> WaitRetractBladeRotateBOriginFeedback(std::string param, uint64_t timeout) const;

        // 等无人机B前勾手原点反馈
        std::pair<int, std::string> WaitLeftHookHandBOriginFeedback(std::string param, uint64_t timeout) const;

        // 等无人机B后勾手原点反馈
        std::pair<int, std::string> WaitRightHookHandBOriginFeedback(std::string param, uint64_t timeout) const;

        // 等平台有无人机B反馈
        std::pair<int, std::string> WaitHaveBUavFeedback(std::string param, uint64_t timeout) const;

        // 等平台无无人机B反馈
        std::pair<int, std::string> WaitNoHaveBUavFeedback(std::string param, uint64_t timeout) const;

        // ========== 等IO：电池夹爪单元 ==========
        // 等电池夹爪原点反馈
        std::pair<int, std::string> WaitBatteryGripperOriginFeedback(std::string param, uint64_t timeout) const;

        // 等电池夹爪内有电池反馈
        std::pair<int, std::string> WaitBatteryGripperClampFeedback(std::string param, uint64_t timeout) const;

        // 等电池夹爪内无电池反馈
        std::pair<int, std::string> WaitBatteryGripperNoClampFeedback(std::string param, uint64_t timeout) const;

        // 等飞机电池杆检测反馈（有）
        std::pair<int, std::string> WaitAircraftBattPoleDetectFeedback(std::string param, uint64_t timeout) const;

        // 等没有飞机电池杆检测反馈
        std::pair<int, std::string> WaitNoAircraftBattPoleDetectFeedback(std::string param, uint64_t timeout) const;

    };
}
