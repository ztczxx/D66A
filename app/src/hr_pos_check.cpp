#include "hr_pos_check.hpp"

#include <cmath>
#include <cstdlib>

namespace hr
{
    bool PosCheck::IsPosition(uint32_t target_pos, int32_t current_pos, uint16_t tolerance)
    {
        if (std::labs((long)(current_pos) - (long)(target_pos)) <= tolerance)
        {
            return true;
        }
        return false;
    }

    bool PosCheck::IsCartesianPosition(const hr::robot::RobotPose &pose,
                                       const hr::config::ServoConfig::robot_pos_cartesian &target,
                                       const hr::config::ServoConfig::robot_tolerance_cartesian &tol)
    {
        const auto &p = pose.tcp_pose;
        return std::fabs(p[0] - target.x) <= tol.x_tolerance &&
               std::fabs(p[1] - target.y) <= tol.y_tolerance &&
               std::fabs(p[2] - target.z) <= tol.z_tolerance &&
               std::fabs(p[3] - target.rx) <= tol.rx_tolerance &&
               std::fabs(p[4] - target.ry) <= tol.ry_tolerance &&
               std::fabs(p[5] - target.rz) <= tol.rz_tolerance;
    }

    bool PosCheck::FindCartesianTarget(const hr::config::ServoConfig::UavConfig &uav,
                                       const std::string &variable_path,
                                       hr::config::ServoConfig::robot_pos_cartesian &out)
    {
        for (const auto &[task_id, task] : uav.robot_tasks)
        {
            (void)task_id;
            if (task.variable_path == variable_path && task.sport_type == 0)
            {
                out = task.cartesian_pos;
                return true;
            }
        }
        return false;
    }

    void PosCheck::CheckPos(uint16_t servo_id, int32_t position, int64_t timeout_ms)
    {
        auto config = hr::config::ConfigFactory::GetServoConfig();
        auto cache = hr::store::StoreFactory::GetCache();
        auto uav_config = config->GetUavConfig();
        std::string key, value;
        if (servo_id == uav_config.acover_id) // 无人机A顶盖
        {
            // 关门位
            key = "servo_pos:acover_close";
            value = IsPosition(uav_config.top_left.top_cover_pos, position, uav_config.acover_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 打开位
            key = "servo_pos:acover_open";
            value = IsPosition(uav_config.top_origin.left_top_cover_origin_pos, position, uav_config.acover_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 中间位
            key = "servo_pos:acover_middle";
            value = IsPosition(uav_config.top_left.top_cover_middle_pos, position, uav_config.acover_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.bcover_id) // 无人机B顶盖
        {
            // 关门位
            key = "servo_pos:bcover_close";
            value = IsPosition(uav_config.top_right.top_cover_pos, position, uav_config.bcover_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 打开位
            key = "servo_pos:bcover_open";
            value = IsPosition(uav_config.top_origin.right_top_cover_origin_pos, position, uav_config.bcover_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 中间位
            key = "servo_pos:bcover_middle";
            value = IsPosition(uav_config.top_right.top_cover_middle_pos, position, uav_config.bcover_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.frontbackclamp_id) // 前后夹
        {
            // 原点
            key = "servo_pos:front_back_clamp_origin";
            value = IsPosition(uav_config.top_origin.front_back_clamp_origin_pos, position, uav_config.frontbackclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 左飞机夹持位
            key = "servo_pos:a_frontclamp_clamp";
            value = IsPosition(uav_config.top_left.front_back_clamp_pos, position, uav_config.frontbackclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 右飞机夹持位
            key = "servo_pos:b_frontclamp_clamp";
            value = IsPosition(uav_config.top_right.front_back_clamp_pos, position, uav_config.frontbackclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.leftclamp_id) // 左夹
        {
            // 原点
            key = "servo_pos:left_clamp_origin";
            value = IsPosition(uav_config.top_origin.left_clamp_origin_pos, position, uav_config.leftclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机A左夹持位
            key = "servo_pos:a_left_clamp";
            value = IsPosition(uav_config.top_left.left_clamp_pos, position, uav_config.leftclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机B左夹持位
            key = "servo_pos:b_left_clamp";
            value = IsPosition(uav_config.top_right.left_clamp_pos, position, uav_config.leftclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机A左夹复推位
            key = "servo_pos:a_left_clamp_repush";
            value = IsPosition(uav_config.top_left.left_clamp_repush_pos, position, uav_config.leftclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机B左夹复推位
            key = "servo_pos:b_left_clamp_repush";
            value = IsPosition(uav_config.top_right.left_clamp_repush_pos, position, uav_config.leftclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.rightclamp_id) // 右夹
        {
            // 原点             
            key = "servo_pos:right_clamp_origin";
            value = IsPosition(uav_config.top_origin.right_clamp_origin_pos, position, uav_config.rightclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机A右夹持位
            key = "servo_pos:a_right_clamp";
            value = IsPosition(uav_config.top_left.right_clamp_pos, position, uav_config.rightclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机B右夹持位
            key = "servo_pos:b_right_clamp";
            value = IsPosition(uav_config.top_right.right_clamp_pos, position, uav_config.rightclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机A右夹复推位
            key = "servo_pos:a_right_clamp_repush";
            value = IsPosition(uav_config.top_left.right_clamp_repush_pos, position, uav_config.rightclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机B右夹复推位
            key = "servo_pos:b_right_clamp_repush";
            value = IsPosition(uav_config.top_right.right_clamp_repush_pos, position, uav_config.rightclamp_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.aliftcolumn_id) // 无人机A平台升降
        {
            // 原点
            key = "servo_pos:aliftcolumn_origin";
            value = IsPosition(uav_config.lifter_origin.left_platform_origin_pos, position, uav_config.aliftcolumn_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 平台到收桨叶位置
            key = "servo_pos:aliftcolumn_platform_to_retract_blade";
            value = IsPosition(uav_config.lifter_a.platform_top_pos, position, uav_config.aliftcolumn_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 平台到接机位置
            key = "servo_pos:aliftcolumn_platform";
            value = IsPosition(uav_config.lifter_a.platform_pos, position, uav_config.aliftcolumn_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.bliftcolumn_id) // 无人机B平台升降
        {
            // 原点
            key = "servo_pos:bliftcolumn_origin";
            value = IsPosition(uav_config.lifter_origin.right_platform_origin_pos, position, uav_config.bliftcolumn_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 平台到收桨叶位置
            key = "servo_pos:bliftcolumn_platform_to_retract_blade";
            value = IsPosition(uav_config.lifter_b.platform_top_pos, position, uav_config.bliftcolumn_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 平台到接机位置
            key = "servo_pos:bliftcolumn_platform";
            value = IsPosition(uav_config.lifter_b.platform_pos, position, uav_config.bliftcolumn_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }       
        else if (servo_id == uav_config.a_retract_blade_lifter_id) // 无人机A拨桨升降
        {
            // 原点
            key = "servo_pos:a_retract_blade_lifter_origin";
            value = IsPosition(uav_config.lifter_origin.left_retract_blade_lifter_origin_pos, position, uav_config.a_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶升降伺服位置
            key = "servo_pos:a_retract_blade_lifter_high";
            value = IsPosition(uav_config.lifter_a.retract_blade_lifter_pos, position, uav_config.a_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶升降伺服升中间位置
            key = "servo_pos:a_retract_blade_lifter_middle";
            value = IsPosition(uav_config.lifter_a.retract_blade_lifter_middle_pos, position, uav_config.a_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶升降伺服首次升起位置
            key = "servo_pos:a_retract_blade_lifter_first";
            value = IsPosition(uav_config.lifter_a.retract_blade_lifter_first_pos, position, uav_config.a_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);           
        }
        else if (servo_id == uav_config.b_retract_blade_lifter_id) // 无人机B拨桨升降
        {
            // 原点
            key = "servo_pos:b_retract_blade_lifter_origin";
            value = IsPosition(uav_config.lifter_origin.right_retract_blade_lifter_origin_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶升降伺服位置
            key = "servo_pos:b_retract_blade_lifter_high";
            value = IsPosition(uav_config.lifter_b.retract_blade_lifter_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶升降伺服升中间位置
            key = "servo_pos:b_retract_blade_lifter_middle";
            value = IsPosition(uav_config.lifter_b.retract_blade_lifter_middle_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶升降伺服首次升起位置
            key = "servo_pos:b_retract_blade_lifter_first";
            value = IsPosition(uav_config.lifter_b.retract_blade_lifter_first_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);           
        }
        else if (servo_id == uav_config.a_retract_blade_rotate_id) // 无人机A拨桨旋转
        {
            // 原点
            key = "servo_pos:a_retract_blade_rotate_origin";
            value = IsPosition(uav_config.lifter_origin.left_retract_blade_rotate_origin_pos, position, uav_config.a_retract_blade_rotate_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms); 
            // 收桨叶旋转伺服位置
            key = "servo_pos:b_retract_blade_rotate_end";
            value = IsPosition(uav_config.lifter_b.retract_blade_rotate_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶旋转伺服旋转中间位置
            key = "servo_pos:b_retract_blade_rotate_middle";
            value = IsPosition(uav_config.lifter_b.retract_blade_rotate_middle_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶旋转伺服首次旋转位置
            key = "servo_pos:b_retract_blade_rotate_first";
            value = IsPosition(uav_config.lifter_b.retract_blade_rotate_first_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);    
        }
        else if (servo_id == uav_config.b_retract_blade_rotate_id) // 无人机B拨桨旋转
        {
            // 原点
            key = "servo_pos:b_retract_blade_rotate_origin";
            value = IsPosition(uav_config.lifter_origin.right_retract_blade_rotate_origin_pos, position, uav_config.b_retract_blade_rotate_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶旋转伺服位置
            key = "servo_pos:b_retract_blade_rotate_end";
            value = IsPosition(uav_config.lifter_b.retract_blade_rotate_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶旋转伺服旋转中间位置
            key = "servo_pos:b_retract_blade_rotate_middle";
            value = IsPosition(uav_config.lifter_b.retract_blade_rotate_middle_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 收桨叶旋转伺服首次旋转位置
            key = "servo_pos:b_retract_blade_rotate_first";
            value = IsPosition(uav_config.lifter_b.retract_blade_rotate_first_pos, position, uav_config.b_retract_blade_lifter_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);    
        }
        else if (servo_id == uav_config.a_left_hook_hand_id) // 无人机A前勾手
        {
            // 原点
            key = "servo_pos:a_left_hook_hand_origin";
            value = IsPosition(uav_config.lifter_origin.a_left_hook_hand_origin_pos, position, uav_config.a_left_hook_hand_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机A前勾手位置
            key = "servo_pos:a_left_hook_hand_pos";
            value = IsPosition(uav_config.lifter_a.left_hook_hand_pos, position, uav_config.a_left_hook_hand_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.a_right_hook_hand_id) // 无人机A后勾手
        {
            // 原点
            key = "servo_pos:a_right_hook_hand_origin";
            value = IsPosition(uav_config.lifter_origin.a_right_hook_hand_origin_pos, position, uav_config.a_right_hook_hand_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机A后勾手位置
            key = "servo_pos:a_right_hook_hand_pos";
            value = IsPosition(uav_config.lifter_a.right_hook_hand_pos, position, uav_config.a_right_hook_hand_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.b_left_hook_hand_id) // 无人机B前勾手
        {
            // 原点
            key = "servo_pos:b_left_hook_hand_origin";
            value = IsPosition(uav_config.lifter_origin.b_left_hook_hand_origin_pos, position, uav_config.b_left_hook_hand_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机B前勾手位置
            key = "servo_pos:b_left_hook_hand_pos";
            value = IsPosition(uav_config.lifter_b.left_hook_hand_pos, position, uav_config.b_left_hook_hand_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.b_right_hook_hand_id) // 无人机B后勾手
        {
            // 原点
            key = "servo_pos:b_right_hook_hand_origin";
            value = IsPosition(uav_config.lifter_origin.b_right_hook_hand_origin_pos, position, uav_config.b_right_hook_hand_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 无人机B后勾手位置
            key = "servo_pos:b_right_hook_hand_pos";
            value = IsPosition(uav_config.lifter_b.right_hook_hand_pos, position, uav_config.b_right_hook_hand_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
        }
        else if (servo_id == uav_config.battery_gripper_id) // 电池夹爪
        {
            // 原点（张开即原点）
            key = "servo_pos:battery_gripper_origin";
            value = IsPosition(uav_config.battery_gripper.open_pos, position, uav_config.battery_gripper_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 电池附近位
            key = "servo_pos:battery_gripper_near";
            value = IsPosition(uav_config.battery_gripper.near_pos, position, uav_config.battery_gripper_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);
            // 关卡扣闭合点
            key = "servo_pos:battery_gripper_handle_close";
            value = IsPosition(uav_config.battery_gripper.handle_close_pos, position, uav_config.battery_gripper_tolerance) ? "1" : "0";
            cache->Set(key, value, timeout_ms);

            // 机械臂左右 pickupB（读 RobotStateCache TCP，随夹爪监控一起刷新上报）
            {
                hr::config::ServoConfig::robot_pos_cartesian target{};
                const auto snap = hr::robot::RobotStateCache::Instance().GetState();
                const bool has_pose = snap.valid && snap.pose.has_value();

                key = "servo_pos:v_pick_up_left_slot_b";
                value = "0";
                if (has_pose && FindCartesianTarget(uav_config, "v_pick_up_left_slot_b", target) &&
                    IsCartesianPosition(*snap.pose, target, uav_config.cartesian_tolerance))
                {
                    value = "1";
                }
                cache->Set(key, value, timeout_ms);

                key = "servo_pos:v_pick_up_right_slot_b";
                value = "0";
                if (has_pose && FindCartesianTarget(uav_config, "v_pick_up_right_slot_b", target) &&
                    IsCartesianPosition(*snap.pose, target, uav_config.cartesian_tolerance))
                {
                    value = "1";
                }
                cache->Set(key, value, timeout_ms);
            }
        }
    }
}