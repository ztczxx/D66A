#include "hr_servo_config_config.hpp"

namespace hr::config
{
    ServoConfig::ServoConfig(const YAML::Node &node)
    {


        const YAML::Node &top_origin = node["top_origin"];
        uav_config_.top_origin = TopServoOriginPos{
            left_top_cover_origin_pos : top_origin["left_top_cover_origin_pos"].as<int32_t>(),
            // 左仓门顶盖原点位置
            right_top_cover_origin_pos : top_origin["right_top_cover_origin_pos"].as<int32_t>(),
            // 右仓门顶盖原点位置
            front_back_clamp_origin_pos : top_origin["front_back_clamp_origin_pos"].as<int32_t>(),
            // 前后井字夹原点位置
            left_clamp_origin_pos : top_origin["left_clamp_origin_pos"].as<int32_t>(),
            // 左井字夹原点位置
            right_clamp_origin_pos : top_origin["right_clamp_origin_pos"].as<int32_t>(),
            // 右井字夹原点位置
            };

        const YAML::Node &top_left = node["top_left"];
        uav_config_.top_left = TopServoPos{
            top_cover_pos : top_left["top_cover_pos"].as<int32_t>(),
            // 仓门顶盖关闭位置
            top_cover_middle_pos : top_left["top_cover_middle_pos"].as<int32_t>(),
            // 仓门顶盖中间位置
            front_back_clamp_pos : top_left["front_back_clamp_pos"].as<int32_t>(),
            // 前后井字夹夹持位置
            left_clamp_pos : top_left["left_clamp_pos"].as<int32_t>(),
            // 左井字夹夹持位置
            right_clamp_pos : top_left["right_clamp_pos"].as<int32_t>(),
            // 右井字夹夹持位置
            left_clamp_repush_pos : top_left["left_clamp_repush_pos"].as<int32_t>(),
            // 左井字夹复推位置
            right_clamp_repush_pos : top_left["right_clamp_repush_pos"].as<int32_t>(),
            // 右井字夹复推位置
        };


        const YAML::Node &top_right = node["top_right"];
        uav_config_.top_right = TopServoPos{
            top_cover_pos : top_right["top_cover_pos"].as<int32_t>(),
            // 仓门顶盖关闭位置
            top_cover_middle_pos : top_right["top_cover_middle_pos"].as<int32_t>(),
            // 仓门顶盖中间位置
            front_back_clamp_pos : top_right["front_back_clamp_pos"].as<int32_t>(),
            // 前后井字夹夹持位置
            left_clamp_pos : top_right["left_clamp_pos"].as<int32_t>(),
            // 左井字夹夹持位置
            right_clamp_pos : top_right["right_clamp_pos"].as<int32_t>(),
            // 右井字夹夹持位置
            left_clamp_repush_pos : top_right["left_clamp_repush_pos"].as<int32_t>(),
            // 左井字夹复推位置
            right_clamp_repush_pos : top_right["right_clamp_repush_pos"].as<int32_t>(),
            // 右井字夹复推位置
        };
            
        const YAML::Node &lifter_origin = node["lifter_origin"];
        uav_config_.lifter_origin = LifterServoOriginPos{
            left_platform_origin_pos : lifter_origin["left_platform_origin_pos"].as<int32_t>(),
            // 左升降平台原点位置
            left_retract_blade_lifter_origin_pos : lifter_origin["left_retract_blade_lifter_origin_pos"].as<int32_t>(),
            // 左收桨叶升降伺服原点位置
            left_retract_blade_rotate_origin_pos : lifter_origin["left_retract_blade_rotate_origin_pos"].as<int32_t>(),
            // 左收桨叶旋转伺服原点位置
            right_platform_origin_pos : lifter_origin["right_platform_origin_pos"].as<int32_t>(),
            // 右升降平台原点位置
            right_retract_blade_lifter_origin_pos : lifter_origin["right_retract_blade_lifter_origin_pos"].as<int32_t>(),
            // 右收桨叶升降伺服原点位置
            right_retract_blade_rotate_origin_pos : lifter_origin["right_retract_blade_rotate_origin_pos"].as<int32_t>(),
            // 右收桨叶旋转伺服原点位置
            a_left_hook_hand_origin_pos : lifter_origin["a_left_hook_hand_origin_pos"].as<int32_t>(),
            // 无人机A前勾手原点位置
            a_right_hook_hand_origin_pos : lifter_origin["a_right_hook_hand_origin_pos"].as<int32_t>(),
            // 无人机A后勾手原点位置
            b_left_hook_hand_origin_pos : lifter_origin["b_left_hook_hand_origin_pos"].as<int32_t>(),
            // 无人机B前勾手原点位置
            b_right_hook_hand_origin_pos : lifter_origin["b_right_hook_hand_origin_pos"].as<int32_t>(),
            // 无人机B后勾手原点位置
        };

        const YAML::Node &lifter_a = node["lifter_a"];
        uav_config_.lifter_a = LifterServoPos{
            platform_top_pos : lifter_a["platform_top_pos"].as<int32_t>(),
            // 平台到收桨叶位置
            platform_pos : lifter_a["platform_pos"].as<int32_t>(),
            // 升降平台位置
            retract_blade_lifter_pos : lifter_a["retract_blade_lifter_pos"].as<int32_t>(),
            // 收桨叶升降伺服位置
            retract_blade_rotate_pos : lifter_a["retract_blade_rotate_pos"].as<int32_t>(),
            // 收桨叶旋转伺服位置
            retract_blade_lifter_middle_pos : lifter_a["retract_blade_lifter_middle_pos"].as<int32_t>(),
            // 收桨叶升降伺服升中间位置
            retract_blade_rotate_middle_pos : lifter_a["retract_blade_rotate_middle_pos"].as<int32_t>(),
            // 收桨叶旋转伺服旋转中间位置
            retract_blade_lifter_first_pos : lifter_a["retract_blade_lifter_first_pos"].as<int32_t>(),
            // 收桨叶升降伺服首次升起位置
            retract_blade_rotate_first_pos : lifter_a["retract_blade_rotate_first_pos"].as<int32_t>(),
            // 收桨叶旋转伺服首次旋转位置
            left_hook_hand_pos : lifter_a["left_hook_hand_pos"].as<int32_t>(),
            // 前勾手位置
            right_hook_hand_pos : lifter_a["right_hook_hand_pos"].as<int32_t>(),
            // 后勾手位置
        };

        const YAML::Node &lifter_b = node["lifter_b"];
        uav_config_.lifter_b = LifterServoPos{
            platform_top_pos : lifter_b["platform_top_pos"].as<int32_t>(),
            // 平台到收桨叶位置
            platform_pos : lifter_b["platform_pos"].as<int32_t>(),
            // 升降平台位置
            retract_blade_lifter_pos : lifter_b["retract_blade_lifter_pos"].as<int32_t>(),
            // 收桨叶升降伺服位置
            retract_blade_rotate_pos : lifter_b["retract_blade_rotate_pos"].as<int32_t>(),
            // 收桨叶旋转伺服位置
            retract_blade_lifter_middle_pos : lifter_b["retract_blade_lifter_middle_pos"].as<int32_t>(),
            // 收桨叶升降伺服升中间位置
            retract_blade_rotate_middle_pos : lifter_b["retract_blade_rotate_middle_pos"].as<int32_t>(),
            // 收桨叶旋转伺服旋转中间位置
            retract_blade_lifter_first_pos : lifter_b["retract_blade_lifter_first_pos"].as<int32_t>(),
            // 收桨叶升降伺服首次升起位置
            retract_blade_rotate_first_pos : lifter_b["retract_blade_rotate_first_pos"].as<int32_t>(),
            // 收桨叶旋转伺服首次旋转位置
            left_hook_hand_pos : lifter_b["left_hook_hand_pos"].as<int32_t>(),
            // 前勾手位置
            right_hook_hand_pos : lifter_b["right_hook_hand_pos"].as<int32_t>(),
            // 后勾手位置
        };

        const YAML::Node &battery_gripper = node["battery_gripper"];
        uav_config_.battery_gripper = BatteryGripperPos{
            open_pos : battery_gripper["open_pos"].as<int32_t>(),
            // 张开位置（即原点）
            near_pos : battery_gripper["near_pos"].as<int32_t>(),
            // 夹到电池附近位置（走位置）
            handle_close_pos : battery_gripper["handle_close_pos"].as<int32_t>(),
            // 关卡扣闭合点（走位置）
            clamp_torque : battery_gripper["clamp_torque"].as<int16_t>(),
            // 夹紧力矩（走力矩，单位%，范围 -100~100）
        };

        // 机械臂任务
        const YAML::Node &robot_tasks = node["robot_tasks"];
        for (const auto &item : robot_tasks)
        {
            const YAML::Node &cart = item["robot_pos_cartesian"];
            const YAML::Node &joint = item["robot_pos_joint"];
            uav_config_.robot_tasks.emplace(item["task_id"].as<int32_t>(), RobotTask{
                task_id : item["task_id"].as<int32_t>(),
                task_path : item["task_path"].as<std::string>(),
                variable_path : item["variable_path"].as<std::string>(),
                sport_type : item["sport_type"].as<int32_t>(),
                cartesian_pos : robot_pos_cartesian{
                    x : cart["x"].as<double>(),
                    y : cart["y"].as<double>(),
                    z : cart["z"].as<double>(),
                    rx : cart["rx"].as<double>(),
                    ry : cart["ry"].as<double>(),
                    rz : cart["rz"].as<double>(),
                },
                joint_pos : robot_pos_joint{
                    j1 : joint["j1"].as<double>(),
                    j2 : joint["j2"].as<double>(),
                    j3 : joint["j3"].as<double>(),
                    j4 : joint["j4"].as<double>(),
                    j5 : joint["j5"].as<double>(),
                    j6 : joint["j6"].as<double>(),
                },
            });
        }

        // 速度，加速时间
        const YAML::Node &go_to_speed = node["go_to_speed"];
        for (const auto &item : go_to_speed)
        {
            uav_config_.go_to_speed.emplace(item["id"].as<uint16_t>(), Servo_speed_set{
                id : item["id"].as<uint16_t>(),
                speed : item["speed"].as<uint16_t>(),
                acc_time : item["acc_time"].as<uint16_t>(),
            });
        }
        // 设备型号
        const YAML::Node &version = node["version"];
        uav_config_.version = version.as<float>();
        // 重试次数
        const YAML::Node &retry_count = node["retry_count"];
        uav_config_.retry_count = retry_count.as<int32_t>();

        // 伺服ID配置
        {
            const YAML::Node &servo_id = node["servo_id"];

            uav_config_.acover_id = servo_id["acover_id"].as<uint16_t>(); // 1 / 0x01 无人机A顶盖
            uav_config_.bcover_id = servo_id["bcover_id"].as<uint16_t>(); // 2 / 0x02 无人机B顶盖
            uav_config_.frontbackclamp_id = servo_id["frontbackclamp_id"].as<uint16_t>(); // 3 / 0x03 前后夹
            uav_config_.leftclamp_id = servo_id["leftclamp_id"].as<uint16_t>(); // 4 / 0x04 左夹
            uav_config_.rightclamp_id = servo_id["rightclamp_id"].as<uint16_t>(); // 5 / 0x05 右夹
            uav_config_.aliftcolumn_id = servo_id["aliftcolumn_id"].as<uint16_t>(); // 6 / 0x06 无人机A平台升降
            uav_config_.a_retract_blade_lifter_id = servo_id["a_retract_blade_lifter_id"].as<uint16_t>(); // 7 / 0x07 无人机A拨桨升降
            uav_config_.a_retract_blade_rotate_id = servo_id["a_retract_blade_rotate_id"].as<uint16_t>(); // 8 / 0x08 无人机A拨桨旋转
            uav_config_.a_left_hook_hand_id = servo_id["a_left_hook_hand_id"].as<uint16_t>(); // 9 / 0x09 无人机A前勾手
            uav_config_.a_right_hook_hand_id = servo_id["a_right_hook_hand_id"].as<uint16_t>(); // 10 / 0x0A 无人机A后勾手
            uav_config_.bliftcolumn_id = servo_id["bliftcolumn_id"].as<uint16_t>(); // 11 / 0x0B 无人机B平台升降
            uav_config_.b_retract_blade_lifter_id = servo_id["b_retract_blade_lifter_id"].as<uint16_t>(); // 12 / 0x0C 无人机B拨桨升降
            uav_config_.b_retract_blade_rotate_id = servo_id["b_retract_blade_rotate_id"].as<uint16_t>(); // 13 / 0x0D 无人机B拨桨旋转
            uav_config_.b_left_hook_hand_id = servo_id["b_left_hook_hand_id"].as<uint16_t>(); // 14 / 0x0E 无人机B前勾手
            uav_config_.b_right_hook_hand_id = servo_id["b_right_hook_hand_id"].as<uint16_t>(); // 15 / 0x0F 无人机B后勾手
            uav_config_.battery_gripper_id = servo_id["battery_gripper_id"].as<uint16_t>(); // 16 / 0x10 电池夹爪
        }

        // 误差范围配置
        {
            const YAML::Node &tolerance = node["servo_tolerance"];

            uav_config_.acover_tolerance = tolerance["acover_tolerance"].as<int32_t>(); // 1 无人机A顶盖
            uav_config_.bcover_tolerance = tolerance["bcover_tolerance"].as<int32_t>(); // 2 无人机B顶盖
            uav_config_.frontbackclamp_tolerance = tolerance["frontbackclamp_tolerance"].as<int32_t>(); // 3 前后夹
            uav_config_.leftclamp_tolerance = tolerance["leftclamp_tolerance"].as<int32_t>(); // 4 左夹
            uav_config_.rightclamp_tolerance = tolerance["rightclamp_tolerance"].as<int32_t>(); // 5 右夹
            uav_config_.aliftcolumn_tolerance = tolerance["aliftcolumn_tolerance"].as<int32_t>(); // 6 无人机A平台升降
            uav_config_.a_retract_blade_lifter_tolerance = tolerance["a_retract_blade_lifter_tolerance"].as<int32_t>(); // 7 无人机A拨桨升降
            uav_config_.a_retract_blade_rotate_tolerance = tolerance["a_retract_blade_rotate_tolerance"].as<int32_t>(); // 8 无人机A拨桨旋转
            uav_config_.a_left_hook_hand_tolerance = tolerance["a_left_hook_hand_tolerance"].as<int32_t>(); // 9 无人机A前勾手
            uav_config_.a_right_hook_hand_tolerance = tolerance["a_right_hook_hand_tolerance"].as<int32_t>(); // 10 无人机A后勾手
            uav_config_.bliftcolumn_tolerance = tolerance["bliftcolumn_tolerance"].as<int32_t>(); // 11 无人机B平台升降
            uav_config_.b_retract_blade_lifter_tolerance = tolerance["b_retract_blade_lifter_tolerance"].as<int32_t>(); // 12 无人机B拨桨升降
            uav_config_.b_retract_blade_rotate_tolerance = tolerance["b_retract_blade_rotate_tolerance"].as<int32_t>(); // 13 无人机B拨桨旋转
            uav_config_.b_left_hook_hand_tolerance = tolerance["b_left_hook_hand_tolerance"].as<int32_t>(); // 14 无人机B前勾手
            uav_config_.b_right_hook_hand_tolerance = tolerance["b_right_hook_hand_tolerance"].as<int32_t>(); // 15 无人机B后勾手
            uav_config_.battery_gripper_tolerance = tolerance["battery_gripper_tolerance"].as<int32_t>(); // 16 电池夹爪位置误差
            uav_config_.battery_gripper_torque_tolerance = tolerance["battery_gripper_torque_tolerance"].as<int32_t>(); // 16 电池夹爪力矩误差
        }

        // 机械臂误差范围
        {
            const YAML::Node &tol = node["robot_tolerance_cartesian"];
            uav_config_.cartesian_tolerance = robot_tolerance_cartesian{
                x_tolerance : tol["x_tolerance"].as<float>(),
                y_tolerance : tol["y_tolerance"].as<float>(),
                z_tolerance : tol["z_tolerance"].as<float>(),
                rx_tolerance : tol["rx_tolerance"].as<float>(),
                ry_tolerance : tol["ry_tolerance"].as<float>(),
                rz_tolerance : tol["rz_tolerance"].as<float>(),
            };
        }
        {
            const YAML::Node &tol = node["robot_tolerance_joint"];
            uav_config_.joint_tolerance = robot_tolerance_joint{
                j1_tolerance : tol["j1_tolerance"].as<float>(),
                j2_tolerance : tol["j2_tolerance"].as<float>(),
                j3_tolerance : tol["j3_tolerance"].as<float>(),
                j4_tolerance : tol["j4_tolerance"].as<float>(),
                j5_tolerance : tol["j5_tolerance"].as<float>(),
                j6_tolerance : tol["j6_tolerance"].as<float>(),
            };
        }
        {
            const YAML::Node &tol = node["safe_return_pickup_b"];
            uav_config_.safe_return_pickup_b_tol = safe_return_pickup_b{
                x_tolerance : tol["x_tolerance"].as<float>(),
                y_tolerance : tol["y_tolerance"].as<float>(),
                z_tolerance : tol["z_tolerance"].as<float>(),
            };
        }

    }
}