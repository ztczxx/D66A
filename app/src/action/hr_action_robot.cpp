#include "hr_action_robot.hpp"

#include "hr_config.hpp"
#include "hr_control_board_util.hpp"
#include "hr_error.hpp"
#include "hr_robot_logger.hpp"
#include "hr_robot_state_cache.hpp"
#include "hr_robot_zmq_client.hpp"
#include "hr_servo_config_config.hpp"
#include "hr_store.hpp"

#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <sstream>
#include <thread>
#include <utility>

namespace hr::action
{
    namespace
    {
        constexpr int32_t kSportCartesian = 0;
        constexpr int32_t kSportJoint = 1;

        // Action 不 Init：只认命令通道是否已由监控建好，未就绪直接报错
        std::pair<int, std::string> EnsureRobotClientReady()
        {
            auto cfg = hr::config::ConfigFactory::GetRobotProxy();
            if (!cfg || !cfg->Enabled())
            {
                return {hr::error::HR_ROBOT_PROXY_DISABLED, "robot_proxy disabled"};
            }
            if (!hr::robot::RobotZmqClient::Instance().IsCommandReady())
            {
                return {hr::error::HR_ROBOT_ZMQ_NOT_READY, "robot zmq client not ready"};
            }
            return {0, {}};
        }

        // param: name=value（取第一个 '='）
        bool ParseNameValue(const std::string &param, std::string &name, std::string &value)
        {
            const auto pos = param.find('=');
            if (pos == std::string::npos || pos == 0 || pos + 1 >= param.size())
            {
                return false;
            }
            name = param.substr(0, pos);
            value = param.substr(pos + 1);
            return !name.empty();
        }

        // Execute 允许的机器人模式：下电 / 空闲 / 正在运行
        bool IsExecuteModeAllowed(hr::robot::RobotMode mode)
        {
            return mode == hr::robot::RobotMode::PowerOff ||
                   mode == hr::robot::RobotMode::Idle ||
                   mode == hr::robot::RobotMode::Running;
        }

        // 急停 DI：本口电平与常见 WaitDI 相反；监控缓存已取反，故 cache '0' = 急停。
        // 只返错，不 ClearActiveTask / 不停机械臂任务。
        constexpr const char *kEmergencyStopPort = "EmergencyStopFeedback";

        bool IsEmergencyStopActive()
        {
            auto board_cfg = hr::config::ConfigFactory::GetControlBoard();
            if (board_cfg)
            {
                const auto &ports = board_cfg->DiscreteInputs().ports;
                const auto it = ports.find(kEmergencyStopPort);
                if (it != ports.end())
                {
                    auto cache = hr::store::StoreFactory::GetCache();
                    auto [di_ptr, code] = cache->Get("digital_input");
                    if (code >= 0 && di_ptr != nullptr)
                    {
                        const size_t idx = it->second.index;
                        if (idx < di_ptr->size())
                        {
                            return (*di_ptr)[idx] == '0';
                        }
                    }
                }
            }

            bool value = false;
            const int ret = hr::device::ControlBoardUtil::ReadDI(kEmergencyStopPort, value, 1);
            if (ret != 0)
            {
                return false;
            }
            return value == true;
        }

        std::pair<int, std::string> EmergencyStopError(const char *where)
        {
            LERROR("FUN {} 检测到急停传感器 EmergencyStopFeedback", where);
            return {hr::error::HR_STOP_SIGNAL_CODE, "emergency stop feedback"};
        }

        constexpr double kDiArrayEps = 1e-8;

        bool ParseBracketArray6(const std::string &s, std::array<double, 6> &out)
        {
            const auto lb = s.find('[');
            const auto rb = s.find(']');
            if (lb == std::string::npos || rb == std::string::npos || rb <= lb)
            {
                return false;
            }
            std::stringstream ss(s.substr(lb + 1, rb - lb - 1));
            std::string item;
            size_t n = 0;
            while (std::getline(ss, item, ','))
            {
                if (n >= 6)
                {
                    return false;
                }
                size_t l = 0;
                while (l < item.size() && std::isspace(static_cast<unsigned char>(item[l])))
                {
                    ++l;
                }
                size_t r = item.size();
                while (r > l && std::isspace(static_cast<unsigned char>(item[r - 1])))
                {
                    --r;
                }
                if (l >= r)
                {
                    return false;
                }
                try
                {
                    out[n++] = std::stod(item.substr(l, r - l));
                }
                catch (...)
                {
                    return false;
                }
            }
            return n == 6;
        }

        bool ArraysEqual6(const std::array<double, 6> &a, const std::array<double, 6> &b)
        {
            for (size_t i = 0; i < 6; ++i)
            {
                if (std::fabs(a[i] - b[i]) > kDiArrayEps)
                {
                    return false;
                }
            }
            return true;
        }

        bool WithinCartesian(const hr::robot::RobotPose &pose,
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

        // 回原点安全窗：相对 pickup B 仅比 xyz，范围来自 servo_config.yaml safe_return_pickup_b
        bool WithinPickupBSafeOriginXyz(const hr::robot::RobotPose &pose,
                                        const hr::config::ServoConfig::robot_pos_cartesian &target,
                                        const hr::config::ServoConfig::safe_return_pickup_b &tol)
        {
            const auto &p = pose.tcp_pose;
            return std::fabs(p[0] - target.x) <= tol.x_tolerance &&
                   std::fabs(p[1] - target.y) <= tol.y_tolerance &&
                   std::fabs(p[2] - target.z) <= tol.z_tolerance;
        }

        bool FindCartesianTargetByVariable(const hr::config::ServoConfig::UavConfig &uav,
                                           const std::string &variable_path,
                                           hr::config::ServoConfig::robot_pos_cartesian &out)
        {
            for (const auto &[task_id, task] : uav.robot_tasks)
            {
                (void)task_id;
                if (task.variable_path == variable_path && task.sport_type == kSportCartesian)
                {
                    out = task.cartesian_pos;
                    return true;
                }
            }
            return false;
        }

        bool WithinJoint(const hr::robot::RobotPose &pose,
                         const hr::config::ServoConfig::robot_pos_joint &target,
                         const hr::config::ServoConfig::robot_tolerance_joint &tol)
        {
            const auto &j = pose.joint_positions;
            return std::fabs(j[0] - target.j1) <= tol.j1_tolerance &&
                   std::fabs(j[1] - target.j2) <= tol.j2_tolerance &&
                   std::fabs(j[2] - target.j3) <= tol.j3_tolerance &&
                   std::fabs(j[3] - target.j4) <= tol.j4_tolerance &&
                   std::fabs(j[4] - target.j5) <= tol.j5_tolerance &&
                   std::fabs(j[5] - target.j6) <= tol.j6_tolerance;
        }
    }

    std::pair<int, std::string> ActionRobot::ExecuteWithPath(const std::string &task_key, const std::string &path,
                                                             uint64_t timeout)
    {
        (void)timeout;
        auto cfg = hr::config::ConfigFactory::GetRobotProxy();
        // 代理未启用时不发任务
        if (!cfg || !cfg->Enabled())
        {
            LERROR("FUN {} robot_proxy disabled", __FUNCTION__);
            return {hr::error::HR_ROBOT_PROXY_DISABLED, "robot_proxy disabled"};
        }
        if (path.empty())
        {
            LERROR("FUN {} task path empty key={}", __FUNCTION__, task_key);
            return {hr::error::HR_ROBOT_TASK_MISSING, "task path empty"};
        }

        auto [ready_rc, ready_msg] = EnsureRobotClientReady();
        if (ready_rc != 0)
        {
            LERROR("FUN {} {}", __FUNCTION__, ready_msg);
            return {ready_rc, ready_msg};
        }

        if (IsEmergencyStopActive())
        {
            return EmergencyStopError(__FUNCTION__);
        }

        // 下发前读监控缓存：三道门都过才 Execute，否则直接失败（不轮询）
        auto snap = hr::robot::RobotStateCache::Instance().GetState();
        // 监控还没拉到有效状态（未连上 / 连续查询失败被清空）
        if (!snap.valid)
        {
            LERROR("FUN {} robot state cache invalid", __FUNCTION__);
            return {hr::error::HR_ROBOT_STATE_INVALID, "robot state cache invalid"};
        }
        // 槽位里还有任务就不能再发。Completed/Failed 仍 has_active，必须先 ClearActiveTask
        // message 也要是 "no active task"；例如 "task dispatched to robot" 视为仍占用
        if (snap.active_task.has_active || snap.active_task.message != "no active task")
        {
            LERROR("FUN {} robot has active task id={} status={} msg={}", __FUNCTION__,
                   snap.active_task.task_id, static_cast<int>(snap.active_task.status),
                   snap.active_task.message);
            return {hr::error::HR_ROBOT_TASK_BUSY, "robot task busy"};
        }
        // 仅允许：下电(3) / 空闲(5) / 正在运行(7)；上电中、保护停等直接拒
        if (!snap.robot_mode.has_value() || !IsExecuteModeAllowed(*snap.robot_mode))
        {
            const int mode_v = snap.robot_mode.has_value() ? static_cast<int>(*snap.robot_mode) : -999;
            const char *mode_name = snap.robot_mode.has_value() ? hr::robot::RobotModeName(*snap.robot_mode) : "unset";
            LERROR("FUN {} robot_mode not allowed mode={} ({})", __FUNCTION__, mode_v, mode_name);
            return {hr::error::HR_ROBOT_MODE_NOT_ALLOWED, "robot mode not allowed"};
        }
        // 控制器程序必须已停（dashboard "Task is stopped"），Playing/Paused 不下发
        if (!snap.task_status.has_value() || *snap.task_status != "Task is stopped")
        {
            LERROR("FUN {} task_status not allowed status={}", __FUNCTION__,
                   snap.task_status.has_value() ? *snap.task_status : "unset");
            return {hr::error::HR_ROBOT_TASK_STATUS_NOT_ALLOWED, "robot task_status not allowed"};
        }

        if (IsEmergencyStopActive())
        {
            return EmergencyStopError(__FUNCTION__);
        }

        // 任务号带毫秒时间戳，避免和上一次重名
        const std::string task_id = task_key + "_" +
                                    std::to_string(std::chrono::duration_cast<std::chrono::milliseconds>(
                                                       std::chrono::system_clock::now().time_since_epoch())
                                                       .count());

        LINFO("FUN {} L {} ExecuteRobotTask key={} path={} id={}", __FUNCTION__, __LINE__, task_key, path, task_id);
        auto [rc, msg] = hr::robot::RobotZmqClient::Instance().ExecuteRobotTask(task_id, path);
        LINFO("FUN {} L {} ExecuteRobotTask done rc={} msg={}", __FUNCTION__, __LINE__, rc, msg);
        return {rc, msg};
    }

    std::pair<int, std::string> ActionRobot::CheckByTaskId(int32_t task_id, uint64_t timeout)
    {
        (void)timeout;
        auto servo_cfg = hr::config::ConfigFactory::GetServoConfig();
        if (!servo_cfg)
        {
            LERROR("FUN {} servo_config missing", __FUNCTION__);
            return {hr::error::HR_ROBOT_CONFIG_MISSING, "servo_config missing"};
        }
        const auto &robot_tasks = servo_cfg->GetUavConfig().robot_tasks;
        auto it = robot_tasks.find(task_id);
        if (it == robot_tasks.end())
        {
            LERROR("FUN {} task_id {} not in servo_config.robot_tasks", __FUNCTION__, task_id);
            return {hr::error::HR_ROBOT_TASK_MISSING, "task_id missing"};
        }
        return CheckDiArrayByTaskPath(it->second.task_path);
    }

    std::pair<int, std::string> ActionRobot::CheckDiArrayByTaskPath(const std::string &path)
    {
        auto [ready_rc, ready_msg] = EnsureRobotClientReady();
        if (ready_rc != 0)
        {
            LERROR("FUN {} {}", __FUNCTION__, ready_msg);
            return {ready_rc, ready_msg};
        }

        auto servo_cfg = hr::config::ConfigFactory::GetServoConfig();
        if (!servo_cfg)
        {
            LERROR("FUN {} servo_config missing", __FUNCTION__);
            return {hr::error::HR_ROBOT_CONFIG_MISSING, "servo_config missing"};
        }
        const auto &uav = servo_cfg->GetUavConfig();
        const hr::config::ServoConfig::RobotTask *task = nullptr;
        for (const auto &kv : uav.robot_tasks)
        {
            if (kv.second.task_path == path)
            {
                task = &kv.second;
                break;
            }
        }
        if (task == nullptr)
        {
            LERROR("FUN {} task_path {} not in robot_tasks", __FUNCTION__, path);
            return {hr::error::HR_ROBOT_TASK_MISSING, "task_path missing"};
        }

        const std::string var_name = task->variable_path;
        if (var_name.empty())
        {
            LERROR("FUN {} task_id {} variable_path empty", __FUNCTION__, task->task_id);
            return {hr::error::HR_ROBOT_TASK_MISSING, "variable_path empty"};
        }

        std::string di_raw;
        auto [di_rc, di_msg] = hr::robot::RobotZmqClient::Instance().GetVariableValue(var_name, di_raw);
        if (di_rc != 0)
        {
            LERROR("FUN {} GetVariableValue name={} failed: {} ({})", __FUNCTION__, var_name, di_msg, di_rc);
            return {di_rc, di_msg};
        }
        std::array<double, 6> got{};
        if (!ParseBracketArray6(di_raw, got))
        {
            LERROR("FUN {} parse {} failed raw={}", __FUNCTION__, var_name, di_raw);
            return {hr::error::HR_ROBOT_VARIABLE_PARSE_FAILED, "parse variable array failed"};
        }

        std::array<double, 6> expect{};
        if (task->sport_type == kSportCartesian)
        {
            expect = {task->cartesian_pos.x, task->cartesian_pos.y, task->cartesian_pos.z,
                      task->cartesian_pos.rx, task->cartesian_pos.ry, task->cartesian_pos.rz};
        }
        else if (task->sport_type == kSportJoint)
        {
            expect = {task->joint_pos.j1, task->joint_pos.j2, task->joint_pos.j3,
                      task->joint_pos.j4, task->joint_pos.j5, task->joint_pos.j6};
        }
        else
        {
            LERROR("FUN {} unsupported sport_type={}", __FUNCTION__, task->sport_type);
            return {hr::error::HR_ROBOT_SPORT_TYPE_UNSUPPORTED, "unsupported sport_type"};
        }

        LINFO("FUN {} L {} var={} yaml path={} expect[{}, {}, {}, {}, {}, {}] got[{}, {}, {}, {}, {}, {}]",
              __FUNCTION__, __LINE__, var_name, path,
              expect[0], expect[1], expect[2], expect[3], expect[4], expect[5],
              got[0], got[1], got[2], got[3], got[4], got[5]);
        if (!ArraysEqual6(got, expect))
        {
            LERROR("FUN {} variable array mismatch path={} var={}", __FUNCTION__, path, var_name);
            return {hr::error::HR_ROBOT_VARIABLE_MISMATCH, "variable array mismatch"};
        }
        return {0, {}};
    }

    std::pair<int, std::string> ActionRobot::ExecuteByTaskId(int32_t task_id, uint64_t timeout)
    {
        auto servo_cfg = hr::config::ConfigFactory::GetServoConfig();
        if (!servo_cfg)
        {
            LERROR("FUN {} servo_config missing", __FUNCTION__);
            return {hr::error::HR_ROBOT_CONFIG_MISSING, "servo_config missing"};
        }

        const auto &robot_tasks = servo_cfg->GetUavConfig().robot_tasks;
        auto it = robot_tasks.find(task_id);
        if (it == robot_tasks.end())
        {
            LERROR("FUN {} task_id {} not in servo_config.robot_tasks", __FUNCTION__, task_id);
            return {hr::error::HR_ROBOT_TASK_MISSING, "task_id missing"};
        }

        const auto &task = it->second;
        LINFO("FUN {} L {} 机械臂设置任务 task_id={} path={} sport_type={}", __FUNCTION__, __LINE__, task.task_id,
              task.task_path, task.sport_type);
        if (task.sport_type == kSportCartesian)
        {
            LINFO("FUN {} L {} 笛卡尔目标 x={} y={} z={} rx={} ry={} rz={}", __FUNCTION__, __LINE__,
                  task.cartesian_pos.x, task.cartesian_pos.y, task.cartesian_pos.z,
                  task.cartesian_pos.rx, task.cartesian_pos.ry, task.cartesian_pos.rz);
        }
        else if (task.sport_type == kSportJoint)
        {
            LINFO("FUN {} L {} 关节目标 j1={} j2={} j3={} j4={} j5={} j6={}", __FUNCTION__, __LINE__,
                  task.joint_pos.j1, task.joint_pos.j2, task.joint_pos.j3, task.joint_pos.j4,
                  task.joint_pos.j5, task.joint_pos.j6);
        }
        return ExecuteWithPath(std::to_string(task.task_id), task.task_path, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitByTaskId(int32_t task_id, uint64_t timeout)
    {
        auto servo_cfg = hr::config::ConfigFactory::GetServoConfig();
        if (!servo_cfg)
        {
            LERROR("FUN {} servo_config missing", __FUNCTION__);
            return {hr::error::HR_ROBOT_CONFIG_MISSING, "servo_config missing"};
        }

        const auto &uav = servo_cfg->GetUavConfig();
        auto it = uav.robot_tasks.find(task_id);
        if (it == uav.robot_tasks.end())
        {
            LERROR("FUN {} task_id {} not in servo_config.robot_tasks", __FUNCTION__, task_id);
            return {hr::error::HR_ROBOT_TASK_MISSING, "task_id missing"};
        }

        const auto &task = it->second;
        LINFO("FUN {} L {} 等待机械臂到位 task_id={} sport_type={} timeout={}ms", __FUNCTION__, __LINE__, task.task_id,
              task.sport_type, timeout);

        if (task.sport_type != kSportCartesian && task.sport_type != kSportJoint)
        {
            LERROR("FUN {} unsupported sport_type={}", __FUNCTION__, task.sport_type);
            return {hr::error::HR_ROBOT_SPORT_TYPE_UNSUPPORTED, "unsupported sport_type"};
        }

        if (task.sport_type == kSportCartesian)
        {
            LINFO("FUN {} L {} 期望笛卡尔 x={} y={} z={} rx={} ry={} rz={}", __FUNCTION__, __LINE__,
                  task.cartesian_pos.x, task.cartesian_pos.y, task.cartesian_pos.z,
                  task.cartesian_pos.rx, task.cartesian_pos.ry, task.cartesian_pos.rz);
        }
        else
        {
            LINFO("FUN {} L {} 期望关节 j1={} j2={} j3={} j4={} j5={} j6={}", __FUNCTION__, __LINE__,
                  task.joint_pos.j1, task.joint_pos.j2, task.joint_pos.j3, task.joint_pos.j4,
                  task.joint_pos.j5, task.joint_pos.j6);
        }

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout);
        for (;;)
        {
            if (IsEmergencyStopActive())
            {
                return EmergencyStopError(__FUNCTION__);
            }

            auto snap = hr::robot::RobotStateCache::Instance().GetState();
            if (snap.valid)
            {
                if (snap.active_task.status == hr::robot::ActiveTaskStatus::Failed)
                {
                    LERROR("FUN {} WaitByTaskId robot task failed task_id={} err={} msg={}", __FUNCTION__,
                           task.task_id, snap.active_task.robot_task_error, snap.active_task.message);
                    return {snap.active_task.robot_task_error != 0 ? snap.active_task.robot_task_error : hr::error::HR_ROBOT_TASK_FAILED,
                            "robot task failed"};
                }

                const bool task_stopped =
                    snap.task_status.has_value() && *snap.task_status == "Task is stopped";
                // 任务 Completed 且控制器已停，才比对点位
                if (snap.active_task.status == hr::robot::ActiveTaskStatus::Completed && task_stopped)
                {
                    if (!snap.pose.has_value())
                    {
                        LINFO("FUN {} L {} 等待机械臂到位 无有效位姿 valid={} has_pose={}", __FUNCTION__, __LINE__,
                              snap.valid, snap.pose.has_value());
                    }
                    else
                    {
                        bool ok = false;
                        if (task.sport_type == kSportCartesian)
                        {
                            const auto &p = snap.pose->tcp_pose;
                            ok = WithinCartesian(*snap.pose, task.cartesian_pos, uav.cartesian_tolerance);
                            LINFO("FUN {} L {} 笛卡尔 期望[{}, {}, {}, {}, {}, {}] 实际[{}, {}, {}, {}, {}, {}] ok={}",
                                  __FUNCTION__, __LINE__,
                                  task.cartesian_pos.x, task.cartesian_pos.y, task.cartesian_pos.z,
                                  task.cartesian_pos.rx, task.cartesian_pos.ry, task.cartesian_pos.rz,
                                  p[0], p[1], p[2], p[3], p[4], p[5], ok);
                        }
                        else
                        {
                            const auto &j = snap.pose->joint_positions;
                            ok = WithinJoint(*snap.pose, task.joint_pos, uav.joint_tolerance);
                            LINFO("FUN {} L {} 关节 期望[{}, {}, {}, {}, {}, {}] 实际[{}, {}, {}, {}, {}, {}] ok={}",
                                  __FUNCTION__, __LINE__,
                                  task.joint_pos.j1, task.joint_pos.j2, task.joint_pos.j3, task.joint_pos.j4,
                                  task.joint_pos.j5, task.joint_pos.j6,
                                  j[0], j[1], j[2], j[3], j[4], j[5], ok);
                        }
                        if (ok)
                        {
                            LINFO("FUN {} L {} 等待机械臂到位 OK task_id={}", __FUNCTION__, __LINE__, task.task_id);
                            return {0, {}};
                        }
                    }
                }
            }

            if (std::chrono::steady_clock::now() >= deadline)
            {
                LERROR("FUN {} WaitByTaskId timeout task_id={} sport_type={}", __FUNCTION__, task.task_id,
                       task.sport_type);
                return {hr::error::HR_ROBOT_WAIT_POS_TIMEOUT, "wait robot position timeout"};
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask1(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(1, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask2(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(2, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask3(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(3, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask4(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(4, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask5(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(5, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask6(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(6, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask7(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(7, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask8(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(8, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask9(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(9, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask10(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(10, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask1(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(1, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask2(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(2, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask3(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(3, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask4(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(4, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask5(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(5, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask6(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(6, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask7(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(7, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask8(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(8, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask9(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(9, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask10(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(10, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask1(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(1, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask2(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(2, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask3(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(3, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask4(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(4, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask5(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(5, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask6(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(6, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask7(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(7, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask8(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(8, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask9(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(9, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask10(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(10, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask11(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(11, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask12(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(12, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask13(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(13, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask14(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(14, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask15(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(15, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask11(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(11, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask12(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(12, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask13(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(13, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask14(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(14, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask15(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(15, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask11(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(11, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask12(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(12, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask13(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(13, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask14(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(14, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask15(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(15, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask16(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(16, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask17(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(17, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask18(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(18, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask16(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(16, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask17(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(17, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask18(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(18, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask16(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(16, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask17(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(17, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask18(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(18, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask19(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(19, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask19(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(19, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask19(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(19, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask20(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(20, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask21(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(21, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask22(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(22, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask23(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(23, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask24(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(24, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask25(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(25, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask20(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(20, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask21(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(21, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask22(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(22, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask23(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(23, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask24(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(24, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask25(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(25, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask20(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(20, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask21(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(21, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask22(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(22, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask23(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(23, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask24(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(24, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask25(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(25, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask26(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(26, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask27(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(27, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask28(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(28, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask26(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(26, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask27(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(27, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask28(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(28, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask26(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(26, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask27(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(27, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask28(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(28, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask29(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(29, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask29(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(29, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask29(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(29, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask30(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(30, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask30(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(30, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask30(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(30, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask31(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(31, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask31(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(31, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask31(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(31, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask32(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(32, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask32(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(32, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask32(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(32, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask33(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(33, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask33(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(33, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask33(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(33, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask34(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(34, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask34(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(34, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask34(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(34, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask35(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(35, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask35(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(35, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask35(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(35, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask36(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(36, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask36(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(36, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask36(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(36, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask37(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(37, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask37(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(37, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask37(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(37, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask38(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(38, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask38(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(38, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask38(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(38, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask39(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(39, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask39(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(39, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask39(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(39, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask40(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(40, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask40(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(40, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask40(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(40, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask41(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(41, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask41(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(41, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask41(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(41, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask42(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(42, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask42(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(42, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask42(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(42, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask43(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(43, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask43(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(43, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask43(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(43, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask44(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(44, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask44(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(44, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask44(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(44, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask45(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(45, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask45(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(45, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask45(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(45, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask46(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(46, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask46(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(46, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask46(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(46, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask47(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(47, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask47(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(47, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask47(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(47, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask48(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(48, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask48(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(48, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask48(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(48, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask49(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(49, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask49(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(49, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask49(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(49, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask50(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(50, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask50(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(50, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask50(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(50, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask51(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(51, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask51(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(51, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask51(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(51, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask52(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(52, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask52(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(52, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask52(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(52, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask53(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(53, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask53(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(53, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask53(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(53, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask54(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(54, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask54(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(54, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask54(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(54, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask55(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(55, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask55(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(55, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask55(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(55, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask56(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(56, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask56(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(56, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask56(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(56, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask57(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(57, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask57(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(57, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask57(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(57, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask58(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(58, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask58(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(58, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask58(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(58, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask59(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(59, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask59(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(59, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask59(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(59, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask60(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(60, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask60(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(60, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask60(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(60, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask61(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(61, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask61(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(61, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask61(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(61, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask62(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(62, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask62(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(62, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask62(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(62, timeout);
    }

    std::pair<int, std::string> ActionRobot::CheckRobotTask63(std::string param, uint64_t timeout)
    {
        (void)param;
        return CheckByTaskId(63, timeout);
    }

    std::pair<int, std::string> ActionRobot::ExecuteRobotTask63(std::string param, uint64_t timeout)
    {
        (void)param;
        return ExecuteByTaskId(63, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTask63(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitByTaskId(63, timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRobotTaskIdle(std::string param, uint64_t timeout)
    {
        (void)param;
        LINFO("FUN {} L {} WaitRobotTaskIdle timeout={}ms", __FUNCTION__, __LINE__, timeout);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout);

        for (;;)
        {
            if (IsEmergencyStopActive())
            {
                return EmergencyStopError(__FUNCTION__);
            }

            auto snap = hr::robot::RobotStateCache::Instance().GetState();
            if (snap.valid)
            {
                // 与 ExecuteWithPath 门禁相同：无活跃任务、模式允许、程序已停。不合规就继续等，不清槽
                const bool no_active = !snap.active_task.has_active && snap.active_task.message == "no active task";
                const bool mode_ok = snap.robot_mode.has_value() && IsExecuteModeAllowed(*snap.robot_mode);
                const bool status_ok = snap.task_status.has_value() && *snap.task_status == "Task is stopped";
                if (no_active && mode_ok && status_ok)
                {
                    LINFO("FUN {} L {} WaitRobotTaskIdle OK", __FUNCTION__, __LINE__);
                    return {0, {}};
                }
            }

            if (std::chrono::steady_clock::now() >= deadline)
            {
                auto snap = hr::robot::RobotStateCache::Instance().GetState();
                const int mode_v = snap.robot_mode.has_value() ? static_cast<int>(*snap.robot_mode) : -999;
                const char *mode_name =
                    snap.robot_mode.has_value() ? hr::robot::RobotModeName(*snap.robot_mode) : "unset";
                LERROR("FUN {} WaitRobotTaskIdle timeout valid={} has_active={} status={} msg={} mode={} ({}) "
                       "task_status={}",
                       __FUNCTION__, snap.valid, snap.active_task.has_active,
                       static_cast<int>(snap.active_task.status), snap.active_task.message, mode_v, mode_name,
                       snap.task_status.has_value() ? *snap.task_status : "unset");
                return {hr::error::HR_ROBOT_WAIT_IDLE_TIMEOUT, "wait robot idle timeout"};
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    std::pair<int, std::string> ActionRobot::WaitSafePointByVariable(const std::string &variable_path,
                                                                    uint64_t timeout)
    {
        auto servo_cfg = hr::config::ConfigFactory::GetServoConfig();
        if (!servo_cfg)
        {
            LERROR("FUN {} servo_config missing", __FUNCTION__);
            return {hr::error::HR_ROBOT_CONFIG_MISSING, "servo_config missing"};
        }

        const auto &uav = servo_cfg->GetUavConfig();
        const hr::config::ServoConfig::RobotTask *task = nullptr;
        for (const auto &kv : uav.robot_tasks)
        {
            if (kv.second.variable_path == variable_path && kv.second.sport_type == kSportCartesian)
            {
                task = &kv.second;
                break;
            }
        }
        if (task == nullptr)
        {
            LERROR("FUN {} variable_path {} not in robot_tasks", __FUNCTION__, variable_path);
            return {hr::error::HR_ROBOT_TASK_MISSING, "variable_path missing"};
        }

        LINFO("FUN {} L {} 等待安全点 var={} task_id={} timeout={}ms", __FUNCTION__, __LINE__, variable_path,
              task->task_id, timeout);
        LINFO("FUN {} L {} 期望笛卡尔 x={} y={} z={} rx={} ry={} rz={}", __FUNCTION__, __LINE__,
              task->cartesian_pos.x, task->cartesian_pos.y, task->cartesian_pos.z, task->cartesian_pos.rx,
              task->cartesian_pos.ry, task->cartesian_pos.rz);

        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout);
        for (;;)
        {
            if (IsEmergencyStopActive())
            {
                return EmergencyStopError(__FUNCTION__);
            }

            auto snap = hr::robot::RobotStateCache::Instance().GetState();
            // 在线：状态缓存有效；无 Pending/Running；程序已停；位姿在安全点误差内
            if (snap.valid)
            {
                const bool no_running =
                    snap.active_task.status != hr::robot::ActiveTaskStatus::Pending &&
                    snap.active_task.status != hr::robot::ActiveTaskStatus::Running;
                const bool status_ok = snap.task_status.has_value() && *snap.task_status == "Task is stopped";
                const bool pose_ok =
                    snap.pose.has_value() &&
                    WithinCartesian(*snap.pose, task->cartesian_pos, uav.cartesian_tolerance);

                if (snap.pose.has_value())
                {
                    const auto &p = snap.pose->tcp_pose;
                    LINFO("FUN {} L {} var={} online={} no_running={} status_ok={} pose_ok={} "
                          "实际[{}, {}, {}, {}, {}, {}]",
                          __FUNCTION__, __LINE__, variable_path, snap.valid, no_running, status_ok, pose_ok,
                          p[0], p[1], p[2], p[3], p[4], p[5]);
                }

                if (no_running && status_ok && pose_ok)
                {
                    LINFO("FUN {} L {} 等待安全点 OK var={}", __FUNCTION__, __LINE__, variable_path);
                    return {0, {}};
                }
            }

            if (std::chrono::steady_clock::now() >= deadline)
            {
                auto snap = hr::robot::RobotStateCache::Instance().GetState();
                LERROR("FUN {} WaitSafePoint timeout var={} valid={} has_active={} status={} msg={} "
                       "task_status={} has_pose={}",
                       __FUNCTION__, variable_path, snap.valid, snap.active_task.has_active,
                       static_cast<int>(snap.active_task.status), snap.active_task.message,
                       snap.task_status.has_value() ? *snap.task_status : "unset", snap.pose.has_value());
                return {hr::error::HR_ROBOT_WAIT_SAFE_TIMEOUT, "wait safe point timeout"};
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    std::pair<int, std::string> ActionRobot::WaitLeftSafePoint(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitSafePointByVariable("v_pick_up_left_slot_b", timeout);
    }

    std::pair<int, std::string> ActionRobot::WaitRightSafePoint(std::string param, uint64_t timeout)
    {
        (void)param;
        return WaitSafePointByVariable("v_pick_up_right_slot_b", timeout);
    }

    bool ActionRobot::IsSafeReturnOriginLeftPickupB(const hr::robot::RobotPose &pose)
    {
        auto servo_cfg = hr::config::ConfigFactory::GetServoConfig();
        if (!servo_cfg)
        {
            return false;
        }
        const auto &uav = servo_cfg->GetUavConfig();
        hr::config::ServoConfig::robot_pos_cartesian target{};
        if (!FindCartesianTargetByVariable(uav, "v_pick_up_left_slot_b", target))
        {
            return false;
        }
        return WithinPickupBSafeOriginXyz(pose, target, uav.safe_return_pickup_b_tol);
    }

    bool ActionRobot::IsSafeReturnOriginRightPickupB(const hr::robot::RobotPose &pose)
    {
        auto servo_cfg = hr::config::ConfigFactory::GetServoConfig();
        if (!servo_cfg)
        {
            return false;
        }
        const auto &uav = servo_cfg->GetUavConfig();
        hr::config::ServoConfig::robot_pos_cartesian target{};
        if (!FindCartesianTargetByVariable(uav, "v_pick_up_right_slot_b", target))
        {
            return false;
        }
        return WithinPickupBSafeOriginXyz(pose, target, uav.safe_return_pickup_b_tol);
    }

    std::pair<int, std::string> ActionRobot::CheckSafeReturnOriginLeftPickupB(std::string param, uint64_t timeout)
    {
        (void)param;
        (void)timeout;
        auto snap = hr::robot::RobotStateCache::Instance().GetState();
        if (!snap.valid || !snap.pose.has_value())
        {
            LERROR("FUN {} L {} 左回准备点安全检查失败：无有效位姿", __FUNCTION__, __LINE__);
            return {hr::error::HR_ROBOT_STATE_INVALID, "robot pose invalid"};
        }
        const auto &p = snap.pose->tcp_pose;
        const bool ok = IsSafeReturnOriginLeftPickupB(*snap.pose);
        LINFO("FUN {} L {} 左回准备点安全检查 ok={} 实际[{}, {}, {}, {}, {}, {}]", __FUNCTION__, __LINE__, ok,
              p[0], p[1], p[2], p[3], p[4], p[5]);
        if (!ok)
        {
            LERROR("FUN {} L {} 左回准备点不安全 code={}", __FUNCTION__, __LINE__,
                   hr::error::HR_ROBOT_UNSAFE_RETURN_ORIGIN);
            return {hr::error::HR_ROBOT_UNSAFE_RETURN_ORIGIN, "unsafe return left pickup B"};
        }
        return {0, {}};
    }

    std::pair<int, std::string> ActionRobot::CheckSafeReturnOriginRightPickupB(std::string param, uint64_t timeout)
    {
        (void)param;
        (void)timeout;
        auto snap = hr::robot::RobotStateCache::Instance().GetState();
        if (!snap.valid || !snap.pose.has_value())
        {
            LERROR("FUN {} L {} 右回准备点安全检查失败：无有效位姿", __FUNCTION__, __LINE__);
            return {hr::error::HR_ROBOT_STATE_INVALID, "robot pose invalid"};
        }
        const auto &p = snap.pose->tcp_pose;
        const bool ok = IsSafeReturnOriginRightPickupB(*snap.pose);
        LINFO("FUN {} L {} 右回准备点安全检查 ok={} 实际[{}, {}, {}, {}, {}, {}]", __FUNCTION__, __LINE__, ok,
              p[0], p[1], p[2], p[3], p[4], p[5]);
        if (!ok)
        {
            LERROR("FUN {} L {} 右回准备点不安全 code={}", __FUNCTION__, __LINE__,
                   hr::error::HR_ROBOT_UNSAFE_RETURN_ORIGIN);
            return {hr::error::HR_ROBOT_UNSAFE_RETURN_ORIGIN, "unsafe return right pickup B"};
        }
        return {0, {}};
    }

    std::pair<int, std::string> ActionRobot::WaitEitherSafePoint(std::string param, uint64_t timeout)
    {
        (void)param;
        auto servo_cfg = hr::config::ConfigFactory::GetServoConfig();
        if (!servo_cfg)
        {
            LERROR("FUN {} servo_config missing", __FUNCTION__);
            return {hr::error::HR_ROBOT_CONFIG_MISSING, "servo_config missing"};
        }

        const auto &uav = servo_cfg->GetUavConfig();
        const hr::config::ServoConfig::RobotTask *left_task = nullptr;
        const hr::config::ServoConfig::RobotTask *right_task = nullptr;
        for (const auto &kv : uav.robot_tasks)
        {
            if (kv.second.sport_type != kSportCartesian)
            {
                continue;
            }
            if (left_task == nullptr && kv.second.variable_path == "v_pick_up_left_slot_b")
            {
                left_task = &kv.second;
            }
            if (right_task == nullptr && kv.second.variable_path == "v_pick_up_right_slot_b")
            {
                right_task = &kv.second;
            }
            if (left_task != nullptr && right_task != nullptr)
            {
                break;
            }
        }
        if (left_task == nullptr || right_task == nullptr)
        {
            LERROR("FUN {} left/right safe point variable missing", __FUNCTION__);
            return {hr::error::HR_ROBOT_TASK_MISSING, "safe point variable missing"};
        }

        LINFO("FUN {} L {} 等待左或右安全点 timeout={}ms", __FUNCTION__, __LINE__, timeout);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout);
        for (;;)
        {
            if (IsEmergencyStopActive())
            {
                return EmergencyStopError(__FUNCTION__);
            }

            auto snap = hr::robot::RobotStateCache::Instance().GetState();
            if (snap.valid)
            {
                const bool no_running =
                    snap.active_task.status != hr::robot::ActiveTaskStatus::Pending &&
                    snap.active_task.status != hr::robot::ActiveTaskStatus::Running;
                const bool status_ok = snap.task_status.has_value() && *snap.task_status == "Task is stopped";
                const bool left_ok =
                    snap.pose.has_value() &&
                    WithinCartesian(*snap.pose, left_task->cartesian_pos, uav.cartesian_tolerance);
                const bool right_ok =
                    snap.pose.has_value() &&
                    WithinCartesian(*snap.pose, right_task->cartesian_pos, uav.cartesian_tolerance);

                if (snap.pose.has_value())
                {
                    const auto &p = snap.pose->tcp_pose;
                    LINFO("FUN {} L {} online={} no_running={} status_ok={} left_ok={} right_ok={} "
                          "实际[{}, {}, {}, {}, {}, {}]",
                          __FUNCTION__, __LINE__, snap.valid, no_running, status_ok, left_ok, right_ok, p[0],
                          p[1], p[2], p[3], p[4], p[5]);
                }

                if (no_running && status_ok && (left_ok || right_ok))
                {
                    LINFO("FUN {} L {} 等待左或右安全点 OK hit={}", __FUNCTION__, __LINE__,
                          left_ok ? "v_pick_up_left_slot_b" : "v_pick_up_right_slot_b");
                    return {0, {}};
                }
            }

            if (std::chrono::steady_clock::now() >= deadline)
            {
                auto snap = hr::robot::RobotStateCache::Instance().GetState();
                LERROR("FUN {} WaitEitherSafePoint timeout valid={} has_active={} status={} msg={} "
                       "task_status={} has_pose={}",
                       __FUNCTION__, snap.valid, snap.active_task.has_active,
                       static_cast<int>(snap.active_task.status), snap.active_task.message,
                       snap.task_status.has_value() ? *snap.task_status : "unset", snap.pose.has_value());
                return {hr::error::HR_ROBOT_WAIT_SAFE_TIMEOUT, "wait either safe point timeout"};
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    std::pair<int, std::string> ActionRobot::GetRobotVariable(std::string param, uint64_t timeout)
    {
        (void)timeout;
        if (param.empty())
        {
            LERROR("FUN {} empty param, expect variable name", __FUNCTION__);
            return {hr::error::HR_ROBOT_PARAM_INVALID, "param expect variable name"};
        }

        auto [ready_rc, ready_msg] = EnsureRobotClientReady();
        if (ready_rc != 0)
        {
            LERROR("FUN {} {}", __FUNCTION__, ready_msg);
            return {ready_rc, ready_msg};
        }

        std::string value;
        LINFO("FUN {} L {} GetRobotVariable name={}", __FUNCTION__, __LINE__, param);
        auto [rc, msg] = hr::robot::RobotZmqClient::Instance().GetVariableValue(param, value);
        LINFO("FUN {} L {} GetRobotVariable done rc={} msg={} value={}", __FUNCTION__, __LINE__, rc, msg, value);
        if (rc != 0)
        {
            return {rc, msg};
        }
        return {0, value};
    }

    std::pair<int, std::string> ActionRobot::SetRobotVariable(std::string param, uint64_t timeout)
    {
        (void)timeout;
        std::string name;
        std::string value;
        if (!ParseNameValue(param, name, value))
        {
            LERROR("FUN {} invalid param '{}', expect name=value", __FUNCTION__, param);
            return {hr::error::HR_ROBOT_PARAM_INVALID, "param expect name=value"};
        }

        auto [ready_rc, ready_msg] = EnsureRobotClientReady();
        if (ready_rc != 0)
        {
            LERROR("FUN {} {}", __FUNCTION__, ready_msg);
            return {ready_rc, ready_msg};
        }

        LINFO("FUN {} L {} SetRobotVariable name={} value={}", __FUNCTION__, __LINE__, name, value);
        auto [rc, msg] = hr::robot::RobotZmqClient::Instance().SetVariableValue(name, value);
        LINFO("FUN {} L {} SetRobotVariable done rc={} msg={}", __FUNCTION__, __LINE__, rc, msg);
        return {rc, msg};
    }

    std::pair<int, std::string> ActionRobot::ClearRobotActiveTask(std::string param, uint64_t timeout)
    {
        (void)param;
        (void)timeout;
        auto [ready_rc, ready_msg] = EnsureRobotClientReady();
        if (ready_rc != 0)
        {
            LERROR("FUN {} {}", __FUNCTION__, ready_msg);
            return {ready_rc, ready_msg};
        }

        auto snap = hr::robot::RobotStateCache::Instance().GetState();
        if (snap.valid && (snap.active_task.status == hr::robot::ActiveTaskStatus::Pending ||
                           snap.active_task.status == hr::robot::ActiveTaskStatus::Running))
        {
            LERROR("FUN {} refuse clear while task {} status={}", __FUNCTION__, snap.active_task.task_id,
                   static_cast<int>(snap.active_task.status));
            return {hr::error::HR_ROBOT_TASK_BUSY, "cannot clear pending/running task"};
        }

        bool cleared = false;
        LINFO("FUN {} L {} ClearRobotActiveTask", __FUNCTION__, __LINE__);
        auto [rc, msg] = hr::robot::RobotZmqClient::Instance().ClearActiveTask(cleared);
        LINFO("FUN {} L {} ClearRobotActiveTask done rc={} cleared={} msg={}", __FUNCTION__, __LINE__, rc, cleared,
              msg);
        return {rc, msg};
    }
}
