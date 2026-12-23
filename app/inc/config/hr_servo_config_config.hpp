#pragma once

#include <yaml-cpp/yaml.h>
#include <cstdint>
#include <string>
#include <unordered_map>

namespace hr::config {
    class ServoConfig {
    public:

        struct Servo_speed_set {
            uint16_t id;
            uint16_t speed;
            uint16_t acc_time;
        };

        struct TopServoOriginPos {
            int32_t left_top_cover_origin_pos; // 左仓门顶盖原点位置
            int32_t right_top_cover_origin_pos; // 右仓门顶盖原点位置
            int32_t front_back_clamp_origin_pos; // 前后井字夹原点位置
            int32_t left_clamp_origin_pos; // 左井字夹原点位置
            int32_t right_clamp_origin_pos; // 右井字夹原点位置
        }; // 顶盖相关   

        struct TopServoPos {
            int32_t top_cover_pos; // 仓门顶盖关闭位置
            int32_t top_cover_middle_pos; // 仓门顶盖中间位置
            int32_t front_back_clamp_pos; // 前后井字夹夹持位置
            int32_t left_clamp_pos; // 左井字夹夹持位置
            int32_t right_clamp_pos; // 右井字夹夹持位置
            int32_t left_clamp_repush_pos; // 左井字夹复推位置
            int32_t right_clamp_repush_pos; // 右井字夹复推位置
        }; // 顶盖相关

        struct LifterServoOriginPos {
            int32_t left_platform_origin_pos; // 左升降平台原点位置
            int32_t left_retract_blade_lifter_origin_pos; // 左收桨叶升降伺服原点位置
            int32_t left_retract_blade_rotate_origin_pos; // 左收桨叶旋转伺服原点位置
            int32_t right_platform_origin_pos; // 右升降平台原点位置
            int32_t right_retract_blade_lifter_origin_pos; // 右收桨叶升降伺服原点位置
            int32_t right_retract_blade_rotate_origin_pos; // 右收桨叶旋转伺服原点位置
            int32_t a_left_hook_hand_origin_pos; // 无人机A前勾手原点位置
            int32_t a_right_hook_hand_origin_pos; // 无人机A后勾手原点位置
            int32_t b_left_hook_hand_origin_pos; // 无人机B前勾手原点位置
            int32_t b_right_hook_hand_origin_pos; // 无人机B后勾手原点位置
        }; // 升降相关
        struct LifterServoPos {
            int32_t platform_top_pos; // 平台到收桨叶位置
            int32_t platform_pos; // 升降平台位置
            int32_t retract_blade_lifter_pos; // 收桨叶升降伺服位置
            int32_t retract_blade_rotate_pos; // 收桨叶旋转伺服位置
            int32_t retract_blade_lifter_middle_pos; // 收桨叶升降伺服升中间位置
            int32_t retract_blade_rotate_middle_pos; // 收桨叶旋转伺服旋转中间位置
            int32_t retract_blade_lifter_first_pos; // 收桨叶升降伺服首次升起位置
            int32_t retract_blade_rotate_first_pos; // 收桨叶旋转伺服首次旋转位置
            int32_t left_hook_hand_pos; // 前勾手位置
            int32_t right_hook_hand_pos; // 后勾手位置
        }; // 升降相关

        struct BatteryGripperPos {
            int32_t open_pos; // 张开位置（即原点）
            int32_t near_pos; // 夹到电池附近位置（走位置）
            int32_t handle_close_pos; // 关卡扣闭合点（走位置）
            int16_t clamp_torque; // 夹紧力矩（走力矩，单位%，范围 -100~100）
        }; // 电池夹爪相关


        struct robot_pos_cartesian {
            double x; // x轴位置
            double y; // y轴位置
            double z; // z轴位置
            double rx; // rx轴位置
            double ry; // ry轴位置
            double rz; // rz轴位置
        }; // 笛卡尔模式位置
        struct robot_pos_joint {
            double j1; // j1轴位置
            double j2; // j2轴位置
            double j3; // j3轴位置
            double j4; // j4轴位置
            double j5; // j5轴位置
            double j6; // j6轴位置
        }; // 关节模式位置
        struct robot_tolerance_cartesian {
            float x_tolerance; // x轴误差范围
            float y_tolerance; // y轴误差范围
            float z_tolerance; // z轴误差范围
            float rx_tolerance; // rx轴误差范围
            float ry_tolerance; // ry轴误差范围
            float rz_tolerance; // rz轴误差范围
        }; // 笛卡尔模式误差范围
        struct robot_tolerance_joint {
            float j1_tolerance; // j1轴误差范围
            float j2_tolerance; // j2轴误差范围
            float j3_tolerance; // j3轴误差范围
            float j4_tolerance; // j4轴误差范围
            float j5_tolerance; // j5轴误差范围
            float j6_tolerance; // j6轴误差范围
        }; // 关节模式误差范围
        struct safe_return_pickup_b {
            float x_tolerance; // 相对 pickupB 回准备点 x 安全范围（米）
            float y_tolerance; // 相对 pickupB 回准备点 y 安全范围（米）
            float z_tolerance; // 相对 pickupB 回准备点 z 安全范围（米）
        }; // 回准备点 pickupB 安全窗，仅比 xyz

        struct RobotTask {
            int32_t task_id; // 任务id
            std::string task_path; // 任务路径
            std::string variable_path; // 变量名路径（Check 用，不再从 task_path 推导）
            int32_t sport_type; // 运动类型
            robot_pos_cartesian cartesian_pos; // 笛卡尔模式位置
            robot_pos_joint joint_pos; // 关节模式位置
        };

        struct UavConfig {

            TopServoOriginPos top_origin; // 顶盖机构原点

            TopServoPos top_left; // 左顶盖机构位置
            TopServoPos top_right; // 右顶盖机构位置
 
            LifterServoOriginPos lifter_origin; // 升降机构原点

            LifterServoPos lifter_a; // 无人机A升降机构位置
            LifterServoPos lifter_b; // 无人机B升降机构位置

            BatteryGripperPos battery_gripper; // 电池夹爪位置
            std::unordered_map<int32_t, RobotTask> robot_tasks; // 机械臂任务

            std::unordered_map<uint16_t, Servo_speed_set> go_to_speed; // 速度

            float version; // 设备型号
            uint16_t retry_count; // 重试次数

            // 伺服ID（与 servo.yaml 的 slave_id 十进制一致，按 1→15 声明）
            uint16_t acover_id; // 1 / 0x01 无人机A顶盖
            uint16_t bcover_id; // 2 / 0x02 无人机B顶盖
            uint16_t frontbackclamp_id; // 3 / 0x03 前后夹
            uint16_t leftclamp_id; // 4 / 0x04 左夹
            uint16_t rightclamp_id; // 5 / 0x05 右夹
            uint16_t aliftcolumn_id; // 6 / 0x06 无人机A平台升降
            uint16_t a_retract_blade_lifter_id; // 7 / 0x07 无人机A拨桨升降
            uint16_t a_retract_blade_rotate_id; // 8 / 0x08 无人机A拨桨旋转
            uint16_t a_left_hook_hand_id; // 9 / 0x09 无人机A前勾手
            uint16_t a_right_hook_hand_id; // 10 / 0x0A 无人机A后勾手
            uint16_t bliftcolumn_id; // 11 / 0x0B 无人机B平台升降
            uint16_t b_retract_blade_lifter_id; // 12 / 0x0C 无人机B拨桨升降
            uint16_t b_retract_blade_rotate_id; // 13 / 0x0D 无人机B拨桨旋转
            uint16_t b_left_hook_hand_id; // 14 / 0x0E 无人机B前勾手
            uint16_t b_right_hook_hand_id; // 15 / 0x0F 无人机B后勾手
            uint16_t battery_gripper_id; // 16 / 0x10 电池夹爪
            // 伺服误差范围（声明顺序与伺服ID相同）
            uint16_t acover_tolerance; // 1 无人机A顶盖
            uint16_t bcover_tolerance; // 2 无人机B顶盖
            uint16_t frontbackclamp_tolerance; // 3 前后夹
            uint16_t leftclamp_tolerance; // 4 左夹
            uint16_t rightclamp_tolerance; // 5 右夹
            uint16_t aliftcolumn_tolerance; // 6 无人机A平台升降
            uint16_t a_retract_blade_lifter_tolerance; // 7 无人机A拨桨升降
            uint16_t a_retract_blade_rotate_tolerance; // 8 无人机A拨桨旋转
            uint16_t a_left_hook_hand_tolerance; // 9 无人机A前勾手
            uint16_t a_right_hook_hand_tolerance; // 10 无人机A后勾手
            uint16_t bliftcolumn_tolerance; // 11 无人机B平台升降
            uint16_t b_retract_blade_lifter_tolerance; // 12 无人机B拨桨升降
            uint16_t b_retract_blade_rotate_tolerance; // 13 无人机B拨桨旋转
            uint16_t b_left_hook_hand_tolerance; // 14 无人机B前勾手
            uint16_t b_right_hook_hand_tolerance; // 15 无人机B后勾手
            uint16_t battery_gripper_tolerance; // 16 电池夹爪位置误差
            uint16_t battery_gripper_torque_tolerance; // 16 电池夹爪力矩误差（夹紧判定用，≈±%）
            robot_tolerance_cartesian cartesian_tolerance; // 笛卡尔模式误差范围
            robot_tolerance_joint joint_tolerance; // 关节模式误差范围
            safe_return_pickup_b safe_return_pickup_b_tol; // 回准备点 pickupB 安全窗

        };

    private:
        UavConfig uav_config_;

    public:
        ServoConfig() = delete;

        ServoConfig(const YAML::Node &node);

        const UavConfig &GetUavConfig() const {
            return uav_config_;
        }
    };
}