#include "hr_action_set_pos.hpp"
#include "hr_device.hpp"
#include "hr_logger.hpp"
#include <cmath>
#include <hr_store.hpp>
#include <sw/redis++/errors.h>
#include "hr_control_board_util.hpp"
#include "hr_sm45bl_util.hpp"
#include "hr_calibration.hpp"
#include "hr_error.hpp"

namespace hr::action
{
    std::ofstream outFile("cal1.txt", std::ios::app);
    // std::ofstream outFile("/dev/null", std::ios::app);
    #define outFile std::cout

    static bool y_in_handle_lifting = false;
    // 延时
    std::pair<int, std::string> ActionSetPos::SleepMs(std::string param, uint64_t timeout) {
        LINFO("FUN {} L {} 延时等 {}ms", __FUNCTION__, __LINE__, timeout);
        usleep(timeout * 1000);
        return {0, "true"};
    }
    // 左仓门顶盖回原点
    std::pair<int, std::string> ActionSetPos::ALeftTopCoverToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.acover_id;
        int32_t position = uav_config_.top_origin.left_top_cover_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左仓门顶盖回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左仓门顶盖回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右仓门顶盖回原点
    std::pair<int, std::string> ActionSetPos::BRightTopCoverToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bcover_id;
        int32_t position = uav_config_.top_origin.right_top_cover_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右仓门顶盖回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右仓门顶盖回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 前后井字夹回原点
    std::pair<int, std::string> ActionSetPos::FrontBackClampToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.frontbackclamp_id;
        int32_t position = uav_config_.top_origin.front_back_clamp_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 前后井字夹回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 前后井字夹回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左井字夹回原点
    std::pair<int, std::string> ActionSetPos::LeftClampToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_origin.left_clamp_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左井字夹回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左井字夹回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右井字夹回原点
    std::pair<int, std::string> ActionSetPos::RightClampToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_origin.right_clamp_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右井字夹回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右井字夹回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左仓门顶盖关闭
    std::pair<int, std::string> ActionSetPos::ALeftTopCoverClose(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.acover_id;
        int32_t position = uav_config_.top_left.top_cover_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左仓门顶盖关闭 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左仓门顶盖关闭 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左仓门顶盖到中间位置
    std::pair<int, std::string> ActionSetPos::ALeftTopCoverToMiddle(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.acover_id;
        int32_t position = uav_config_.top_left.top_cover_middle_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左仓门顶盖到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左仓门顶盖到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左飞机前后井字夹夹持
    std::pair<int, std::string> ActionSetPos::ALeftUavFrontBackClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.frontbackclamp_id;
        int32_t position = uav_config_.top_left.front_back_clamp_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左飞机前后井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左飞机前后井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左飞机左井字夹夹持
    std::pair<int, std::string> ActionSetPos::ALeftUavLeftClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_left.left_clamp_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左飞机左井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左飞机左井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左飞机右井字夹夹持
    std::pair<int, std::string> ActionSetPos::ALeftUavRightClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_left.right_clamp_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左飞机右井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左飞机右井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左飞机左井字夹复推
    std::pair<int, std::string> ActionSetPos::AUavLeftClampRePush(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_left.left_clamp_repush_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左飞机左井字夹复推 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左飞机左井字夹复推 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左飞机右井字夹复推
    std::pair<int, std::string> ActionSetPos::AUavRightClampRePush(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_left.right_clamp_repush_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左飞机右井字夹复推 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左飞机右井字夹复推 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右仓门顶盖关闭
    std::pair<int, std::string> ActionSetPos::BRightTopCoverClose(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bcover_id;
        int32_t position = uav_config_.top_right.top_cover_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右仓门顶盖关闭 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右仓门顶盖关闭 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右仓门顶盖到中间位置
    std::pair<int, std::string> ActionSetPos::BRightTopCoverToMiddle(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bcover_id;
        int32_t position = uav_config_.top_right.top_cover_middle_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右仓门顶盖到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右仓门顶盖到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右飞机前后井字夹夹持
    std::pair<int, std::string> ActionSetPos::BRightUavFrontBackClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.frontbackclamp_id;
        int32_t position = uav_config_.top_right.front_back_clamp_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右飞机前后井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右飞机前后井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右飞机左井字夹夹持
    std::pair<int, std::string> ActionSetPos::BRightUavLeftClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_right.left_clamp_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右飞机左井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右飞机左井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右飞机右井字夹夹持
    std::pair<int, std::string> ActionSetPos::BRightUavRightClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_right.right_clamp_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右飞机右井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右飞机右井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右飞机左井字夹复推
    std::pair<int, std::string> ActionSetPos::BUavLeftClampRePush(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_right.left_clamp_repush_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右飞机左井字夹复推 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右飞机左井字夹复推 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右飞机右井字夹复推
    std::pair<int, std::string> ActionSetPos::BUavRightClampRePush(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_right.right_clamp_repush_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右飞机右井字夹复推 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右飞机右井字夹复推 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左升降平台回原点
    std::pair<int, std::string> ActionSetPos::ALeftPlatformToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.aliftcolumn_id;
        int32_t position = uav_config_.lifter_origin.left_platform_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左升降平台回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左升降平台回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右升降平台回原点
    std::pair<int, std::string> ActionSetPos::BRightPlatformToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bliftcolumn_id;
        int32_t position = uav_config_.lifter_origin.right_platform_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右升降平台回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右升降平台回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左收桨叶升降回原点
    std::pair<int, std::string> ActionSetPos::ALeftRetractBladeLifterToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_origin.left_retract_blade_lifter_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左收桨叶升降回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左收桨叶升降回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右收桨叶升降回原点
    std::pair<int, std::string> ActionSetPos::BRightRetractBladeLifterToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_origin.right_retract_blade_lifter_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右收桨叶升降回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右收桨叶升降回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左收桨叶旋转回原点
    std::pair<int, std::string> ActionSetPos::ALeftRetractBladeRotateToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_origin.left_retract_blade_rotate_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左收桨叶旋转回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左收桨叶旋转回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右收桨叶旋转回原点
    std::pair<int, std::string> ActionSetPos::BRightRetractBladeRotateToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_origin.right_retract_blade_rotate_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右收桨叶旋转回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右收桨叶旋转回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 前勾手回原点
    std::pair<int, std::string> ActionSetPos::ALeftHookHandToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_left_hook_hand_id;
        int32_t position = uav_config_.lifter_origin.a_left_hook_hand_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 前勾手回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 前勾手回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机A后勾手回原点
    std::pair<int, std::string> ActionSetPos::ARightHookHandToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_right_hook_hand_id;
        int32_t position = uav_config_.lifter_origin.a_right_hook_hand_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 无人机A后勾手回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 无人机A后勾手回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 后勾手回原点
    std::pair<int, std::string> ActionSetPos::BRightUavLeftHookHandToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_left_hook_hand_id;
        int32_t position = uav_config_.lifter_origin.b_left_hook_hand_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 后勾手回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 后勾手回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机B后勾手回原点
    std::pair<int, std::string> ActionSetPos::BRightUavRightHookHandToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_right_hook_hand_id;
        int32_t position = uav_config_.lifter_origin.b_right_hook_hand_origin_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 无人机B后勾手回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 无人机B后勾手回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左升降平台到收桨叶位置
    std::pair<int, std::string> ActionSetPos::ALeftPlatformToTop(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.aliftcolumn_id;
        int32_t position = uav_config_.lifter_a.platform_top_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左升降平台到收桨叶位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左升降平台到收桨叶位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左升降平台到接机位置
    std::pair<int, std::string> ActionSetPos::ALeftPlatformToWaitUav(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.aliftcolumn_id;
        int32_t position = uav_config_.lifter_a.platform_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左升降平台到接机位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左升降平台到接机位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左收桨叶升降到最高点位置
    std::pair<int, std::string> ActionSetPos::ALeftRetractBladeLifterUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_a.retract_blade_lifter_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左收桨叶升降到最高点位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左收桨叶升降到最高点位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左收桨叶旋转到收桨位置
    std::pair<int, std::string> ActionSetPos::ALeftRetractBladeRotateToRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_a.retract_blade_rotate_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左收桨叶旋转到收桨位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左收桨叶旋转到收桨位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左收桨叶升降到中间位置
    std::pair<int, std::string> ActionSetPos::ALeftRetractBladeLifterMidUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_a.retract_blade_lifter_middle_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左收桨叶升降到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左收桨叶升降到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左收桨叶旋转到中间位置
    std::pair<int, std::string> ActionSetPos::ALeftRetractBladeRotateToMidRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_a.retract_blade_rotate_middle_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左收桨叶旋转到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左收桨叶旋转到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左收桨叶升降到首次升起位置
    std::pair<int, std::string> ActionSetPos::ALeftRetractBladeLifterFirstUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_a.retract_blade_lifter_first_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左收桨叶升降到首次升起位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左收桨叶升降到首次升起位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左收桨叶旋转首次旋转位置
    std::pair<int, std::string> ActionSetPos::ALeftRetractBladeRotateToFirstRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_a.retract_blade_rotate_first_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 左收桨叶旋转首次旋转位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 左收桨叶旋转首次旋转位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 前勾手勾住
    std::pair<int, std::string> ActionSetPos::ALeftUavLeftHookHandAction(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_left_hook_hand_id;
        int32_t position = uav_config_.lifter_a.left_hook_hand_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 前勾手勾住 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 前勾手勾住 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机A后勾手勾住
    std::pair<int, std::string> ActionSetPos::ALeftUavRightHookHandAction(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_right_hook_hand_id;
        int32_t position = uav_config_.lifter_a.right_hook_hand_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 无人机A后勾手勾住 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 无人机A后勾手勾住 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右升降平台到收桨叶位置
    std::pair<int, std::string> ActionSetPos::BRightPlatformToTop(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bliftcolumn_id;
        int32_t position = uav_config_.lifter_b.platform_top_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右升降平台到收桨叶位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右升降平台到收桨叶位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右升降平台到接机位置
    std::pair<int, std::string> ActionSetPos::BRightPlatformToWaitUav(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bliftcolumn_id;
        int32_t position = uav_config_.lifter_b.platform_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右升降平台到接机位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右升降平台到接机位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右收桨叶升降到最高点位置
    std::pair<int, std::string> ActionSetPos::BRightRetractBladeLifterUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_b.retract_blade_lifter_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右收桨叶升降到最高点位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右收桨叶升降到最高点位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右收桨叶旋转到收桨位置
    std::pair<int, std::string> ActionSetPos::BRightRetractBladeRotateToRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_b.retract_blade_rotate_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右收桨叶旋转到收桨位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右收桨叶旋转到收桨位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右收桨叶升降到中间位置
    std::pair<int, std::string> ActionSetPos::BRightRetractBladeLifterMidUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_b.retract_blade_lifter_middle_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右收桨叶升降到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右收桨叶升降到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右收桨叶旋转到中间位置
    std::pair<int, std::string> ActionSetPos::BRightRetractBladeRotateToMidRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_b.retract_blade_rotate_middle_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右收桨叶旋转到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右收桨叶旋转到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右收桨叶升降到首次升起位置
    std::pair<int, std::string> ActionSetPos::BRightRetractBladeLifterFirstUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_b.retract_blade_lifter_first_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右收桨叶升降到首次升起位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右收桨叶升降到首次升起位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右收桨叶旋转首次旋转位置
    std::pair<int, std::string> ActionSetPos::BRightRetractBladeRotateToFirstRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_b.retract_blade_rotate_first_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 右收桨叶旋转首次旋转位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 右收桨叶旋转首次旋转位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 后勾手勾住
    std::pair<int, std::string> ActionSetPos::BRightUavLeftHookHandAction(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_left_hook_hand_id;
        int32_t position = uav_config_.lifter_b.left_hook_hand_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 后勾手勾住 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 后勾手勾住 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机B后勾手勾住
    std::pair<int, std::string> ActionSetPos::BRightUavRightHookHandAction(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_right_hook_hand_id;
        int32_t position = uav_config_.lifter_b.right_hook_hand_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 无人机B后勾手勾住 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 无人机B后勾手勾住 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // ========== 电池夹爪位置 ==========
    // 电池夹爪回原点（张开即原点，走位置）
    std::pair<int, std::string> ActionSetPos::BatteryGripperToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.battery_gripper_id;
        int32_t position = uav_config_.battery_gripper.open_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 电池夹爪回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 电池夹爪回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 电池夹爪到电池附近（走位置）
    std::pair<int, std::string> ActionSetPos::BatteryGripperToNear(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.battery_gripper_id;
        int32_t position = uav_config_.battery_gripper.near_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 电池夹爪到电池附近 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 电池夹爪到电池附近 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 电池夹爪到关卡扣闭合点（走位置）
    std::pair<int, std::string> ActionSetPos::BatteryGripperToHandleClose(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.battery_gripper_id;
        int32_t position = uav_config_.battery_gripper.handle_close_pos;
        uint16_t speed = uav_config_.go_to_speed.at(id).speed;
        uint16_t acc_time = uav_config_.go_to_speed.at(id).acc_time;
        LINFO("FUN {} L {} 电池夹爪到关卡扣闭合点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::ServoRunToPosition(id,
                                                            position,
                                                            speed,
                                                            acc_time,
                                                            uav_config_.retry_count,
                                                            timeout,
                                                            signal);
        LINFO("FUN {} L {} 电池夹爪到关卡扣闭合点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 电池夹爪夹紧电池（走力矩）
    std::pair<int, std::string> ActionSetPos::BatteryGripperClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.battery_gripper_id;
        int16_t torque = uav_config_.battery_gripper.clamp_torque;
        LINFO("FUN {} L {} 电池夹爪夹紧电池 力矩{}%", __FUNCTION__, __LINE__, torque);
        int ret = hr::device::ServoUtil::ServoRunTorque(id,
                                                        torque,
                                                        uav_config_.retry_count,
                                                        timeout,
                                                        signal);
        LINFO("FUN {} L {} 电池夹爪夹紧电池 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // ========== 伺服失能 ==========
    // 左顶盖伺服失能
    std::pair<int, std::string> ActionSetPos::ACoverformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.acover_id;
        LINFO("FUN {} L {} 左顶盖伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 左顶盖伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右顶盖伺服失能
    std::pair<int, std::string> ActionSetPos::BCoverformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bcover_id;
        LINFO("FUN {} L {} 右顶盖伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 右顶盖伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 前后夹伺服失能
    std::pair<int, std::string> ActionSetPos::FrontBackClampformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.frontbackclamp_id;
        LINFO("FUN {} L {} 前后夹伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 前后夹伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左夹伺服失能
    std::pair<int, std::string> ActionSetPos::LeftClampformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        LINFO("FUN {} L {} 左夹伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 左夹伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右夹伺服失能
    std::pair<int, std::string> ActionSetPos::RightClampformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        LINFO("FUN {} L {} 右夹伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 右夹伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机A平台升降伺服失能
    std::pair<int, std::string> ActionSetPos::APlatformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.aliftcolumn_id;
        LINFO("FUN {} L {} 无人机A平台升降伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机A平台升降伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机A拨桨升降伺服失能
    std::pair<int, std::string> ActionSetPos::ARetractBladeLifterformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_lifter_id;
        LINFO("FUN {} L {} 无人机A拨桨升降伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机A拨桨升降伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机A拨桨旋转伺服失能
    std::pair<int, std::string> ActionSetPos::ARetractBladeRotateformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_rotate_id;
        LINFO("FUN {} L {} 无人机A拨桨旋转伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机A拨桨旋转伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机A前勾手伺服失能
    std::pair<int, std::string> ActionSetPos::ALeftHookHandformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_left_hook_hand_id;
        LINFO("FUN {} L {} 无人机A前勾手伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机A前勾手伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机A后勾手伺服失能
    std::pair<int, std::string> ActionSetPos::ARightHookHandformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_right_hook_hand_id;
        LINFO("FUN {} L {} 无人机A后勾手伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机A后勾手伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机B平台升降伺服失能
    std::pair<int, std::string> ActionSetPos::BPlatformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bliftcolumn_id;
        LINFO("FUN {} L {} 无人机B平台升降伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机B平台升降伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机B拨桨升降伺服失能
    std::pair<int, std::string> ActionSetPos::BRetractBladeLifterformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_lifter_id;
        LINFO("FUN {} L {} 无人机B拨桨升降伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机B拨桨升降伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机B拨桨旋转伺服失能
    std::pair<int, std::string> ActionSetPos::BRetractBladeRotateformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_rotate_id;
        LINFO("FUN {} L {} 无人机B拨桨旋转伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机B拨桨旋转伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机B前勾手伺服失能
    std::pair<int, std::string> ActionSetPos::BLeftHookHandformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_left_hook_hand_id;
        LINFO("FUN {} L {} 无人机B前勾手伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机B前勾手伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 无人机B后勾手伺服失能
    std::pair<int, std::string> ActionSetPos::BRightHookHandformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_right_hook_hand_id;
        LINFO("FUN {} L {} 无人机B后勾手伺服失能", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 无人机B后勾手伺服失能 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 电池夹爪伺服失能（失能后抱闸自动抱紧）
    std::pair<int, std::string> ActionSetPos::BatteryGripperformServoDisable(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.battery_gripper_id;
        LINFO("FUN {} L {} 电池夹爪伺服失能（抱闸自动抱紧）", __FUNCTION__, __LINE__);
        int ret = hr::device::ServoUtil::ServoDisable(id, uav_config_.retry_count, timeout, signal);
        LINFO("FUN {} L {} 电池夹爪伺服失能（抱闸自动抱紧） 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

}
