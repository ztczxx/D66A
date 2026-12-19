#include "hr_action_set_pos.hpp"
#include "hr_device.hpp"
#include "hr_logger.hpp"
#include <cmath>
#include <sw/redis++/errors.h>
#include "hr_control_board_util.hpp"
#include "hr_sm45bl_util.hpp"
#include "hr_calibration.hpp"
#include "hr_error.hpp"

namespace hr::action
{
    std::ofstream out2File("cal2.txt", std::ios::app);
    #define out2File std::cout
    // 等左仓门顶盖回原点
    std::pair<int, std::string> ActionSetPos::WaitALeftTopCoverToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.acover_id;
        int32_t position = uav_config_.top_origin.left_top_cover_origin_pos;
        uint16_t tolerance = uav_config_.acover_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左仓门顶盖回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左仓门顶盖回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右仓门顶盖回原点
    std::pair<int, std::string> ActionSetPos::WaitBRightTopCoverToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bcover_id;
        int32_t position = uav_config_.top_origin.right_top_cover_origin_pos;
        uint16_t tolerance = uav_config_.bcover_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右仓门顶盖回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右仓门顶盖回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等前后井字夹回原点
    std::pair<int, std::string> ActionSetPos::WaitFrontBackClampToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.frontbackclamp_id;
        int32_t position = uav_config_.top_origin.front_back_clamp_origin_pos;
        uint16_t tolerance = uav_config_.frontbackclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等前后井字夹回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等前后井字夹回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左井字夹回原点
    std::pair<int, std::string> ActionSetPos::WaitLeftClampToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_origin.left_clamp_origin_pos;
        uint16_t tolerance = uav_config_.leftclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左井字夹回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左井字夹回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右井字夹回原点
    std::pair<int, std::string> ActionSetPos::WaitRightClampToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_origin.right_clamp_origin_pos;
        uint16_t tolerance = uav_config_.rightclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右井字夹回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右井字夹回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左仓门顶盖关闭
    std::pair<int, std::string> ActionSetPos::WaitALeftTopCoverClose(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.acover_id;
        int32_t position = uav_config_.top_left.top_cover_pos;
        uint16_t tolerance = uav_config_.acover_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左仓门顶盖关闭 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左仓门顶盖关闭 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左仓门顶盖到中间位置
    std::pair<int, std::string> ActionSetPos::WaitALeftTopCoverToMiddle(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.acover_id;
        int32_t position = uav_config_.top_left.top_cover_middle_pos;
        uint16_t tolerance = uav_config_.acover_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左仓门顶盖到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左仓门顶盖到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左飞机前后井字夹夹持
    std::pair<int, std::string> ActionSetPos::WaitALeftUavFrontBackClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.frontbackclamp_id;
        int32_t position = uav_config_.top_left.front_back_clamp_pos;
        uint16_t tolerance = uav_config_.frontbackclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左飞机前后井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左飞机前后井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左飞机左井字夹夹持
    std::pair<int, std::string> ActionSetPos::WaitALeftUavLeftClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_left.left_clamp_pos;
        uint16_t tolerance = uav_config_.leftclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左飞机左井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左飞机左井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左飞机左井字夹在正常夹持行程范围内
    std::pair<int, std::string> ActionSetPos::WaitALeftClampIsInGripStrokeRange(std::string param, uint64_t timeout) const {
        int32_t real_pos;
        uint16_t id = uav_config_.leftclamp_id;
        int32_t clamp_pos = uav_config_.top_left.left_clamp_pos;
        int32_t open_pos = uav_config_.top_origin.left_clamp_origin_pos;
        uint16_t tolerance = uav_config_.leftclamp_tolerance;
        int ret = hr::device::ServoUtil::GetRealtimePosition(id, real_pos, uav_config_.retry_count, timeout, signal);
        if (ret != 0) {
            LINFO("FUN {} L {} 左井字夹位置获取失败 ret{}", __FUNCTION__, __LINE__, ret);
            return std::make_pair(ret, std::string());
        }
        LINFO("id {}  real_pos {} open_pos {} clamp_pos {} tolerance {}", id, real_pos, open_pos, clamp_pos, tolerance);
        if (abs(real_pos - clamp_pos) <= tolerance || (clamp_pos - real_pos) >= 0) {
            LINFO("FUN {} L {} 左飞机左井字夹在正常夹持行程范围内", __FUNCTION__, __LINE__);
            return std::make_pair(0, std::string());
        } else {
            LINFO("FUN {} L {} 左飞机左井字夹在正常夹持行程范围外，在有飞机时影响左飞机右井字夹夹持 ", __FUNCTION__, __LINE__);
            return std::make_pair(hr::error::HR_OUT_POSITION_CODE, std::string());
        }
        return std::make_pair(hr::error::HR_OUT_POSITION_CODE, std::string());
    }

    // 等左飞机右井字夹夹持
    std::pair<int, std::string> ActionSetPos::WaitALeftUavRightClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_left.right_clamp_pos;
        uint16_t tolerance = uav_config_.rightclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左飞机右井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左飞机右井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左飞机左井字夹复推
    std::pair<int, std::string> ActionSetPos::WaitAUavLeftClampRePush(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_left.left_clamp_repush_pos;
        uint16_t tolerance = uav_config_.leftclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左飞机左井字夹复推 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左飞机左井字夹复推 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左飞机右井字夹复推
    std::pair<int, std::string> ActionSetPos::WaitAUavRightClampRePush(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_left.right_clamp_repush_pos;
        uint16_t tolerance = uav_config_.rightclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左飞机右井字夹复推 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左飞机右井字夹复推 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右仓门顶盖关闭
    std::pair<int, std::string> ActionSetPos::WaitBRightTopCoverClose(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bcover_id;
        int32_t position = uav_config_.top_right.top_cover_pos;
        uint16_t tolerance = uav_config_.bcover_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右仓门顶盖关闭 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右仓门顶盖关闭 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右仓门顶盖到中间位置
    std::pair<int, std::string> ActionSetPos::WaitBRightTopCoverToMiddle(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bcover_id;
        int32_t position = uav_config_.top_right.top_cover_middle_pos;
        uint16_t tolerance = uav_config_.bcover_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右仓门顶盖到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右仓门顶盖到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右飞机前后井字夹夹持
    std::pair<int, std::string> ActionSetPos::WaitBRightUavFrontBackClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.frontbackclamp_id;
        int32_t position = uav_config_.top_right.front_back_clamp_pos;
        uint16_t tolerance = uav_config_.frontbackclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右飞机前后井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右飞机前后井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右飞机左井字夹夹持
    std::pair<int, std::string> ActionSetPos::WaitBRightUavLeftClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_right.left_clamp_pos;
        uint16_t tolerance = uav_config_.leftclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右飞机左井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右飞机左井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右飞机右井字夹夹持
    std::pair<int, std::string> ActionSetPos::WaitBRightUavRightClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_right.right_clamp_pos;
        uint16_t tolerance = uav_config_.rightclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右飞机右井字夹夹持 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右飞机右井字夹夹持 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右飞机右井字夹在正常夹持行程范围内
    std::pair<int, std::string> ActionSetPos::WaitBRightClampIsInGripStrokeRange(std::string param, uint64_t timeout) const {
        int32_t real_pos;
        uint16_t id = uav_config_.rightclamp_id;
        int32_t clamp_pos = uav_config_.top_right.right_clamp_pos;
        int32_t open_pos = uav_config_.top_origin.right_clamp_origin_pos;
        uint16_t tolerance = uav_config_.rightclamp_tolerance;
        int ret = hr::device::ServoUtil::GetRealtimePosition(id, real_pos, uav_config_.retry_count, timeout, signal);
        if (ret != 0) {
            LINFO("FUN {} L {} 右井字夹位置获取失败 ret{}", __FUNCTION__, __LINE__, ret);
            return std::make_pair(ret, std::string());
        }
        LINFO("id {}  real_pos {} open_pos {} clamp_pos {} tolerance {}", id, real_pos, open_pos, clamp_pos, tolerance);
        if (abs(real_pos - clamp_pos) <= tolerance || (clamp_pos - real_pos) >= 0) {
            LINFO("FUN {} L {} 右飞机右井字夹在正常夹持行程范围内", __FUNCTION__, __LINE__);
            return std::make_pair(0, std::string());
        } else {
            LINFO("FUN {} L {} 右飞机右井字夹在正常夹持行程范围外，在有飞机时影响右飞机左井字夹夹持 ", __FUNCTION__, __LINE__);
            return std::make_pair(hr::error::HR_OUT_POSITION_CODE, std::string());
        }
        return std::make_pair(hr::error::HR_OUT_POSITION_CODE, std::string());
    }

    // 等右飞机左井字夹复推
    std::pair<int, std::string> ActionSetPos::WaitBUavLeftClampRePush(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.leftclamp_id;
        int32_t position = uav_config_.top_right.left_clamp_repush_pos;
        uint16_t tolerance = uav_config_.leftclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右飞机左井字夹复推 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右飞机左井字夹复推 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右飞机右井字夹复推
    std::pair<int, std::string> ActionSetPos::WaitBUavRightClampRePush(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.rightclamp_id;
        int32_t position = uav_config_.top_right.right_clamp_repush_pos;
        uint16_t tolerance = uav_config_.rightclamp_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右飞机右井字夹复推 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右飞机右井字夹复推 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左升降平台回原点
    std::pair<int, std::string> ActionSetPos::WaitALeftPlatformToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.aliftcolumn_id;
        int32_t position = uav_config_.lifter_origin.left_platform_origin_pos;
        uint16_t tolerance = uav_config_.aliftcolumn_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左升降平台回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左升降平台回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右升降平台回原点
    std::pair<int, std::string> ActionSetPos::WaitBRightPlatformToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bliftcolumn_id;
        int32_t position = uav_config_.lifter_origin.right_platform_origin_pos;
        uint16_t tolerance = uav_config_.bliftcolumn_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右升降平台回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右升降平台回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左收桨叶升降回原点
    std::pair<int, std::string> ActionSetPos::WaitALeftRetractBladeLifterToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_origin.left_retract_blade_lifter_origin_pos;
        uint16_t tolerance = uav_config_.a_retract_blade_lifter_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左收桨叶升降回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左收桨叶升降回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右收桨叶升降回原点
    std::pair<int, std::string> ActionSetPos::WaitBRightRetractBladeLifterToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_origin.right_retract_blade_lifter_origin_pos;
        uint16_t tolerance = uav_config_.b_retract_blade_lifter_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右收桨叶升降回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右收桨叶升降回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左收桨叶旋转回原点
    std::pair<int, std::string> ActionSetPos::WaitALeftRetractBladeRotateToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_origin.left_retract_blade_rotate_origin_pos;
        uint16_t tolerance = uav_config_.a_retract_blade_rotate_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左收桨叶旋转回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左收桨叶旋转回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右收桨叶旋转回原点
    std::pair<int, std::string> ActionSetPos::WaitBRightRetractBladeRotateToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_origin.right_retract_blade_rotate_origin_pos;
        uint16_t tolerance = uav_config_.b_retract_blade_rotate_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右收桨叶旋转回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右收桨叶旋转回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等前勾手回原点
    std::pair<int, std::string> ActionSetPos::WaitALeftHookHandToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_left_hook_hand_id;
        int32_t position = uav_config_.lifter_origin.a_left_hook_hand_origin_pos;
        uint16_t tolerance = uav_config_.a_left_hook_hand_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等前勾手回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等前勾手回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机A后勾手回原点
    std::pair<int, std::string> ActionSetPos::WaitARightHookHandToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_right_hook_hand_id;
        int32_t position = uav_config_.lifter_origin.a_right_hook_hand_origin_pos;
        uint16_t tolerance = uav_config_.a_right_hook_hand_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等无人机A后勾手回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等无人机A后勾手回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等后勾手回原点
    std::pair<int, std::string> ActionSetPos::WaitBRightUavLeftHookHandToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_left_hook_hand_id;
        int32_t position = uav_config_.lifter_origin.b_left_hook_hand_origin_pos;
        uint16_t tolerance = uav_config_.b_left_hook_hand_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等后勾手回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等后勾手回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机B后勾手回原点
    std::pair<int, std::string> ActionSetPos::WaitBRightUavRightHookHandToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_right_hook_hand_id;
        int32_t position = uav_config_.lifter_origin.b_right_hook_hand_origin_pos;
        uint16_t tolerance = uav_config_.b_right_hook_hand_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等无人机B后勾手回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等无人机B后勾手回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 左平台是否在接机或收桨叶位置？
    std::pair<int, std::string> ActionSetPos::WaitAPlatformToWaitUavOrTop(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.aliftcolumn_id;
        int32_t realposition;
        int32_t position = uav_config_.lifter_a.platform_pos;
        int32_t position2 = uav_config_.lifter_a.platform_top_pos;
        uint16_t tolerance = uav_config_.aliftcolumn_tolerance;
        int ret = hr::device::ServoUtil::GetRealtimePosition(id, realposition, uav_config_.retry_count, timeout,
                                                             signal);
        if (ret != 0) {
            LINFO("FUN {} L {} 左平台位置获取失败 ret{}", __FUNCTION__, __LINE__, ret);
            return std::make_pair(ret, std::string());
        }

        LINFO("id {}  realposition {} position {} position2 {} tolerance {}", id, realposition, position, position2,
              tolerance);
        if ((abs(realposition - position) < tolerance) || (abs(realposition - position2) < tolerance)) {
            LINFO("FUN {} L {} 左平台在接机或收桨叶位置", __FUNCTION__, __LINE__);
            return std::make_pair(0, std::string());
        } else {
            LINFO("FUN {} L {} 左平台不在接机或收桨叶位置 ", __FUNCTION__, __LINE__);
            return std::make_pair(hr::error::HR_OUT_POSITION_CODE, std::string());
        }
        return std::make_pair(hr::error::HR_OUT_POSITION_CODE, std::string());
    }

    // 等左升降平台到收桨叶位置
    std::pair<int, std::string> ActionSetPos::WaitALeftPlatformToTop(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.aliftcolumn_id;
        int32_t position = uav_config_.lifter_a.platform_top_pos;
        uint16_t tolerance = uav_config_.aliftcolumn_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左升降平台到收桨叶位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左升降平台到收桨叶位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左升降平台到接机位置
    std::pair<int, std::string> ActionSetPos::WaitALeftPlatformToWaitUav(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.aliftcolumn_id;
        int32_t position = uav_config_.lifter_a.platform_pos;
        uint16_t tolerance = uav_config_.aliftcolumn_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左升降平台到接机位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左升降平台到接机位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左收桨叶升降到最高点位置
    std::pair<int, std::string> ActionSetPos::WaitALeftRetractBladeLifterUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_a.retract_blade_lifter_pos;
        uint16_t tolerance = uav_config_.a_retract_blade_lifter_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左收桨叶升降到最高点位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左收桨叶升降到最高点位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左收桨叶旋转到收桨位置
    std::pair<int, std::string> ActionSetPos::WaitALeftRetractBladeRotateToRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_a.retract_blade_rotate_pos;
        uint16_t tolerance = uav_config_.a_retract_blade_rotate_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左收桨叶旋转到收桨位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左收桨叶旋转到收桨位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左收桨叶升降到中间位置
    std::pair<int, std::string> ActionSetPos::WaitALeftRetractBladeLifterMidUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_a.retract_blade_lifter_middle_pos;
        uint16_t tolerance = uav_config_.a_retract_blade_lifter_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左收桨叶升降到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左收桨叶升降到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左收桨叶旋转到中间位置
    std::pair<int, std::string> ActionSetPos::WaitALeftRetractBladeRotateToMidRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_a.retract_blade_rotate_middle_pos;
        uint16_t tolerance = uav_config_.a_retract_blade_rotate_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左收桨叶旋转到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左收桨叶旋转到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左收桨叶升降到首次升起位置
    std::pair<int, std::string> ActionSetPos::WaitALeftRetractBladeLifterFirstUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_a.retract_blade_lifter_first_pos;
        uint16_t tolerance = uav_config_.a_retract_blade_lifter_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左收桨叶升降到首次升起位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左收桨叶升降到首次升起位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等左收桨叶旋转首次旋转位置
    std::pair<int, std::string> ActionSetPos::WaitALeftRetractBladeRotateToFirstRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_a.retract_blade_rotate_first_pos;
        uint16_t tolerance = uav_config_.a_retract_blade_rotate_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等左收桨叶旋转首次旋转位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等左收桨叶旋转首次旋转位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等前勾手勾住
    std::pair<int, std::string> ActionSetPos::WaitALeftUavLeftHookHandAction(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_left_hook_hand_id;
        int32_t position = uav_config_.lifter_a.left_hook_hand_pos;
        uint16_t tolerance = uav_config_.a_left_hook_hand_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等前勾手勾住 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等前勾手勾住 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机A后勾手勾住
    std::pair<int, std::string> ActionSetPos::WaitALeftUavRightHookHandAction(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.a_right_hook_hand_id;
        int32_t position = uav_config_.lifter_a.right_hook_hand_pos;
        uint16_t tolerance = uav_config_.a_right_hook_hand_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等无人机A后勾手勾住 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等无人机A后勾手勾住 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 右平台是否在接机或收桨叶位置？
    std::pair<int, std::string> ActionSetPos::WaitBPlatformToWaitUavOrTop(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bliftcolumn_id;
        int32_t realposition;
        int32_t position = uav_config_.lifter_b.platform_pos;
        int32_t position2 = uav_config_.lifter_b.platform_top_pos;
        uint16_t tolerance = uav_config_.bliftcolumn_tolerance;
        int ret = hr::device::ServoUtil::GetRealtimePosition(id, realposition, uav_config_.retry_count, timeout,
                                                             signal);
        if (ret != 0) {
            LINFO("FUN {} L {} 右平台位置获取失败 ret{}", __FUNCTION__, __LINE__, ret);
            return std::make_pair(ret, std::string());
        }

        LINFO("id {}  realposition {} position {} position2 {} tolerance {}", id, realposition, position, position2,
              tolerance);
        if ((abs(realposition - position) < tolerance) || (abs(realposition - position2) < tolerance)) {
            LINFO("FUN {} L {} 右平台在接机或收桨叶位置", __FUNCTION__, __LINE__);
            return std::make_pair(0, std::string());
        } else {
            LINFO("FUN {} L {} 右平台不在接机或收桨叶位置 ", __FUNCTION__, __LINE__);
            return std::make_pair(hr::error::HR_OUT_POSITION_CODE, std::string());
        }
        return std::make_pair(hr::error::HR_OUT_POSITION_CODE, std::string());
    }

    // 等右升降平台到收桨叶位置
    std::pair<int, std::string> ActionSetPos::WaitBRightPlatformToTop(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bliftcolumn_id;
        int32_t position = uav_config_.lifter_b.platform_top_pos;
        uint16_t tolerance = uav_config_.bliftcolumn_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右升降平台到收桨叶位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右升降平台到收桨叶位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右升降平台到接机位置
    std::pair<int, std::string> ActionSetPos::WaitBRightPlatformToWaitUav(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.bliftcolumn_id;
        int32_t position = uav_config_.lifter_b.platform_pos;
        uint16_t tolerance = uav_config_.bliftcolumn_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右升降平台到接机位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右升降平台到接机位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右收桨叶升降到最高点位置
    std::pair<int, std::string> ActionSetPos::WaitBRightRetractBladeLifterUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_b.retract_blade_lifter_pos;
        uint16_t tolerance = uav_config_.b_retract_blade_lifter_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右收桨叶升降到最高点位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右收桨叶升降到最高点位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右收桨叶旋转到收桨位置
    std::pair<int, std::string> ActionSetPos::WaitBRightRetractBladeRotateToRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_b.retract_blade_rotate_pos;
        uint16_t tolerance = uav_config_.b_retract_blade_rotate_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右收桨叶旋转到收桨位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右收桨叶旋转到收桨位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右收桨叶升降到中间位置
    std::pair<int, std::string> ActionSetPos::WaitBRightRetractBladeLifterMidUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_b.retract_blade_lifter_middle_pos;
        uint16_t tolerance = uav_config_.b_retract_blade_lifter_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右收桨叶升降到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右收桨叶升降到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右收桨叶旋转到中间位置
    std::pair<int, std::string> ActionSetPos::WaitBRightRetractBladeRotateToMidRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_b.retract_blade_rotate_middle_pos;
        uint16_t tolerance = uav_config_.b_retract_blade_rotate_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右收桨叶旋转到中间位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右收桨叶旋转到中间位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右收桨叶升降到首次升起位置
    std::pair<int, std::string> ActionSetPos::WaitBRightRetractBladeLifterFirstUp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_lifter_id;
        int32_t position = uav_config_.lifter_b.retract_blade_lifter_first_pos;
        uint16_t tolerance = uav_config_.b_retract_blade_lifter_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右收桨叶升降到首次升起位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右收桨叶升降到首次升起位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等右收桨叶旋转首次旋转位置
    std::pair<int, std::string> ActionSetPos::WaitBRightRetractBladeRotateToFirstRotating(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_retract_blade_rotate_id;
        int32_t position = uav_config_.lifter_b.retract_blade_rotate_first_pos;
        uint16_t tolerance = uav_config_.b_retract_blade_rotate_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等右收桨叶旋转首次旋转位置 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等右收桨叶旋转首次旋转位置 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等后勾手勾住
    std::pair<int, std::string> ActionSetPos::WaitBRightUavLeftHookHandAction(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_left_hook_hand_id;
        int32_t position = uav_config_.lifter_b.left_hook_hand_pos;
        uint16_t tolerance = uav_config_.b_left_hook_hand_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等后勾手勾住 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等后勾手勾住 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等无人机B后勾手勾住
    std::pair<int, std::string> ActionSetPos::WaitBRightUavRightHookHandAction(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.b_right_hook_hand_id;
        int32_t position = uav_config_.lifter_b.right_hook_hand_pos;
        uint16_t tolerance = uav_config_.b_right_hook_hand_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等无人机B后勾手勾住 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等无人机B后勾手勾住 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // ========== 等：电池夹爪位置 ==========
    // 等电池夹爪回原点（张开即原点，走位置）
    std::pair<int, std::string> ActionSetPos::WaitBatteryGripperToOrigin(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.battery_gripper_id;
        int32_t position = uav_config_.battery_gripper.open_pos;
        uint16_t tolerance = uav_config_.battery_gripper_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等电池夹爪回原点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等电池夹爪回原点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等电池夹爪到电池附近（走位置）
    std::pair<int, std::string> ActionSetPos::WaitBatteryGripperToNear(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.battery_gripper_id;
        int32_t position = uav_config_.battery_gripper.near_pos;
        uint16_t tolerance = uav_config_.battery_gripper_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等电池夹爪到电池附近 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等电池夹爪到电池附近 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等电池夹爪到关卡扣闭合点（走位置）
    std::pair<int, std::string> ActionSetPos::WaitBatteryGripperToHandleClose(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.battery_gripper_id;
        int32_t position = uav_config_.battery_gripper.handle_close_pos;
        uint16_t tolerance = uav_config_.battery_gripper_tolerance;
        LINFO("id {} position {} tolerance {}", id, position, tolerance);
        LINFO("FUN {} L {} 等电池夹爪到关卡扣闭合点 位置{}", __FUNCTION__, __LINE__, position);
        int ret = hr::device::ServoUtil::WaitServoPosition(id,
                                                           position,
                                                           tolerance,
                                                           uav_config_.retry_count,
                                                           timeout,
                                                           signal);
        LINFO("FUN {} L {} 等电池夹爪到关卡扣闭合点 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }

    // 等电池夹爪夹紧电池（走力矩）
    std::pair<int, std::string> ActionSetPos::WaitBatteryGripperClamp(std::string param, uint64_t timeout) const {
        uint16_t id = uav_config_.battery_gripper_id;
        int16_t torque = uav_config_.battery_gripper.clamp_torque;
        uint16_t tolerance = uav_config_.battery_gripper_torque_tolerance;
        LINFO("id {} torque {} tolerance {}", id, torque, tolerance);
        LINFO("FUN {} L {} 等电池夹爪夹紧电池 力矩{}%", __FUNCTION__, __LINE__, torque);
        int ret = hr::device::ServoUtil::WaitServoTorque(id,
                                                         torque,
                                                         tolerance,
                                                         uav_config_.retry_count,
                                                         timeout,
                                                         signal);
        LINFO("FUN {} L {} 等电池夹爪夹紧电池 结束结果为 {}", __FUNCTION__, __LINE__, ret);
        return std::make_pair(ret, std::string());
    }
}
