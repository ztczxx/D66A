//
// Created by ztc on 26-9-8.
//
#include "hr_action_set_pos.hpp"
#include "hr_device.hpp"
#include "hr_logger.hpp"
#include <cmath>
#include <sw/redis++/errors.h>
#include "hr_control_board_util.hpp"

#define PRINTF_WAIT_ORIGIN(str, ret) \
do { \
if ((ret) != 0) { \
LERROR("FUN {} L {} {}失败 错误码为{}", __FUNCTION__, __LINE__, (str), (ret)); \
} else { \
LINFO("FUN {} L {} {}成功 值为{}", __FUNCTION__, __LINE__, (str), (ret)); \
} \
} while (0)

namespace hr::action {

    // ========== 等IO：顶盖单元 ==========
    // 等左顶盖原点反馈
    std::pair<int, std::string> ActionSetPos::WaitTopCoverAOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("TopCoverAOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等左顶盖原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等右顶盖原点反馈
    std::pair<int, std::string> ActionSetPos::WaitTopCoverBOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("TopCoverBOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等右顶盖原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等前后井字夹原点反馈
    std::pair<int, std::string> ActionSetPos::WaitFrontRearClampOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("FrontRearClampOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等前后井字夹原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等左井字夹原点反馈
    std::pair<int, std::string> ActionSetPos::WaitLeftClampOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("LeftClampOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等左井字夹原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等右井字夹原点反馈
    std::pair<int, std::string> ActionSetPos::WaitRightClampOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("RightClampOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等右井字夹原点反馈", ret);
        return std::make_pair(ret, std::string());
    }


    // ========== 等IO：无人机A升降平台单元 ==========
    // 等左升降平台原点反馈
    std::pair<int, std::string> ActionSetPos::WaitPlatformAOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("PlatformAOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等左升降平台原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机A收桨叶升降伺服原点反馈
    std::pair<int, std::string> ActionSetPos::WaitRetractBladeLifterAOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("RetractBladeLifterAOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等无人机A收桨叶升降伺服原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机A收桨叶旋转伺服原点反馈
    std::pair<int, std::string> ActionSetPos::WaitRetractBladeRotateAOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("RetractBladeRotateAOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等无人机A收桨叶旋转伺服原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机A前勾手原点反馈
    std::pair<int, std::string> ActionSetPos::WaitALeftHookHandOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("FrontHookHandAOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等无人机A前勾手原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机A后勾手原点反馈
    std::pair<int, std::string> ActionSetPos::WaitARightHookHandOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("BackHookHandAOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等无人机A后勾手原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等平台有无人机A反馈
    std::pair<int, std::string> ActionSetPos::WaitHaveAUavFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("PlatformHaveUavAFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等平台有无人机A反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等平台无无人机A反馈
    std::pair<int, std::string> ActionSetPos::WaitNoHaveAUavFeedback(std::string param, uint64_t timeout) const {
        bool value = true; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("PlatformHaveUavAFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等平台无无人机A反馈", ret);
        return std::make_pair(ret, std::string());
    }


    // ========== 等IO：无人机B升降平台单元 ==========
    // 等右升降平台原点反馈
    std::pair<int, std::string> ActionSetPos::WaitPlatformBOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("PlatformBOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等右升降平台原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机B收桨叶升降伺服原点反馈
    std::pair<int, std::string> ActionSetPos::WaitRetractBladeLifterBOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("RetractBladeLifterBOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等无人机B收桨叶升降伺服原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机B收桨叶旋转伺服原点反馈
    std::pair<int, std::string> ActionSetPos::WaitRetractBladeRotateBOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("RetractBladeRotateBOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等无人机B收桨叶旋转伺服原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机B前勾手原点反馈
    std::pair<int, std::string> ActionSetPos::WaitLeftHookHandBOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("FrontHookHandBOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等无人机B前勾手原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机B后勾手原点反馈
    std::pair<int, std::string> ActionSetPos::WaitRightHookHandBOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("BackHookHandBOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等无人机B后勾手原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等平台有无人机B反馈
    std::pair<int, std::string> ActionSetPos::WaitHaveBUavFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("PlatformHaveUavBFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等平台有无人机B反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等平台无无人机B反馈
    std::pair<int, std::string> ActionSetPos::WaitNoHaveBUavFeedback(std::string param, uint64_t timeout) const {
        bool value = true; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("PlatformHaveUavBFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等平台无无人机B反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // ========== 等IO：电池夹爪单元 ==========
    // 等电池夹爪原点反馈
    std::pair<int, std::string> ActionSetPos::WaitBatteryGripperOriginFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("MachineClampOriginFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等电池夹爪原点反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等电池夹爪内有电池反馈
    std::pair<int, std::string> ActionSetPos::WaitBatteryGripperClampFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("MachineClampClampFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等电池夹爪内有电池反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等电池夹爪内无电池反馈
    std::pair<int, std::string> ActionSetPos::WaitBatteryGripperNoClampFeedback(std::string param, uint64_t timeout) const {
        bool value = true; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("MachineClampClampFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等电池夹爪内无电池反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等飞机电池杆检测反馈（有）
    std::pair<int, std::string> ActionSetPos::WaitAircraftBattPoleDetectFeedback(std::string param, uint64_t timeout) const {
        bool value = false; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("AircraftBattPoleDetectFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等飞机电池杆检测反馈", ret);
        return std::make_pair(ret, std::string());
    }

    // 等没有飞机电池杆检测反馈
    std::pair<int, std::string> ActionSetPos::WaitNoAircraftBattPoleDetectFeedback(std::string param, uint64_t timeout) const {
        bool value = true; // 期望io
        // io默认高电位
        int ret = hr::device::ControlBoardUtil::WaitDI("AircraftBattPoleDetectFeedback", value, uav_config_.retry_count,
                                                       timeout, signal);
        PRINTF_WAIT_ORIGIN("等没有飞机电池杆检测反馈", ret);
        return std::make_pair(ret, std::string());
    }

}
