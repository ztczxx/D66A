#include "hr_action_robot.hpp"

#include "hr_config.hpp"
#include "hr_error.hpp"
#include "hr_logger.hpp"
#include "hr_robot_state_cache.hpp"
#include "hr_robot_zmq_client.hpp"
#include "hr_servo_config_config.hpp"

#include <chrono>
#include <cmath>
#include <thread>
#include <utility>

namespace hr::action
{
    namespace
    {
        constexpr int32_t kSportCartesian = 0;
        constexpr int32_t kSportJoint = 1;
        constexpr int kTaskBusy = 5; // 与 elibot_message::ErrorCode::kTaskBusy 一致

        // Action 不 Init：只认命令通道是否已由监控建好，未就绪直接报错
        std::pair<int, std::string> EnsureRobotClientReady()
        {
            auto cfg = hr::config::ConfigFactory::GetRobotProxy();
            if (!cfg || !cfg->Enabled())
            {
                return {hr::error::HR_CMD_NOT_EXIST, "robot_proxy disabled"};
            }
            if (!hr::robot::RobotZmqClient::Instance().IsCommandReady())
            {
                return {hr::error::HR_CMD_NOT_EXIST, "robot zmq client not ready"};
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

        bool IsTerminal(hr::robot::ActiveTaskStatus s)
        {
            return s == hr::robot::ActiveTaskStatus::Completed || s == hr::robot::ActiveTaskStatus::Failed;
        }

        // 有活跃任务且还在 Pending 或 Running，才算忙
        bool IsBusy(const hr::robot::ActiveTaskSnapshot &t)
        {
            if (!t.has_active)
            {
                return false;
            }
            return t.status == hr::robot::ActiveTaskStatus::Pending || t.status == hr::robot::ActiveTaskStatus::Running;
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
            return {hr::error::HR_CMD_NOT_EXIST, "robot_proxy disabled"};
        }
        if (path.empty())
        {
            LERROR("FUN {} task path empty key={}", __FUNCTION__, task_key);
            return {hr::error::HR_CMD_NOT_EXIST, "task path empty"};
        }

        auto [ready_rc, ready_msg] = EnsureRobotClientReady();
        if (ready_rc != 0)
        {
            LERROR("FUN {} {}", __FUNCTION__, ready_msg);
            return {ready_rc, ready_msg};
        }

        // 有活跃任务在 Pending/Running 时直接报错，不再自动 Clear
        auto snap = hr::robot::RobotStateCache::Instance().GetState();
        if (snap.valid && IsBusy(snap.active_task))
        {
            LERROR("FUN {} robot task busy id={} status={}", __FUNCTION__, snap.active_task.task_id,
                   static_cast<int>(snap.active_task.status));
            return {kTaskBusy, "robot task busy"};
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

    std::pair<int, std::string> ActionRobot::ExecuteByTaskId(int32_t task_id, uint64_t timeout)
    {
        auto servo_cfg = hr::config::ConfigFactory::GetServoConfig();
        if (!servo_cfg)
        {
            LERROR("FUN {} servo_config missing", __FUNCTION__);
            return {hr::error::HR_CMD_NOT_EXIST, "servo_config missing"};
        }

        const auto &robot_tasks = servo_cfg->GetUavConfig().robot_tasks;
        auto it = robot_tasks.find(task_id);
        if (it == robot_tasks.end())
        {
            LERROR("FUN {} task_id {} not in servo_config.robot_tasks", __FUNCTION__, task_id);
            return {hr::error::HR_CMD_NOT_EXIST, "task_id missing"};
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
            return {hr::error::HR_CMD_NOT_EXIST, "servo_config missing"};
        }

        const auto &uav = servo_cfg->GetUavConfig();
        auto it = uav.robot_tasks.find(task_id);
        if (it == uav.robot_tasks.end())
        {
            LERROR("FUN {} task_id {} not in servo_config.robot_tasks", __FUNCTION__, task_id);
            return {hr::error::HR_CMD_NOT_EXIST, "task_id missing"};
        }

        const auto &task = it->second;
        LINFO("FUN {} L {} 等待机械臂到位 task_id={} sport_type={} timeout={}ms", __FUNCTION__, __LINE__, task.task_id,
              task.sport_type, timeout);

        if (task.sport_type != kSportCartesian && task.sport_type != kSportJoint)
        {
            LERROR("FUN {} unsupported sport_type={}", __FUNCTION__, task.sport_type);
            return {hr::error::HR_CMD_NOT_EXIST, "unsupported sport_type"};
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
            auto snap = hr::robot::RobotStateCache::Instance().GetState();
            if (snap.valid && snap.pose.has_value())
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
            else
            {
                LINFO("FUN {} L {} 等待机械臂到位 无有效位姿 valid={} has_pose={}", __FUNCTION__, __LINE__,
                      snap.valid, snap.pose.has_value());
            }

            if (std::chrono::steady_clock::now() >= deadline)
            {
                LERROR("FUN {} WaitByTaskId timeout task_id={} sport_type={}", __FUNCTION__, task.task_id,
                       task.sport_type);
                return {hr::error::HR_TIMEOUT_CODE, "wait robot position timeout"};
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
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

    std::pair<int, std::string> ActionRobot::WaitRobotTaskIdle(std::string param, uint64_t timeout)
    {
        (void)param;
        LINFO("FUN {} L {} WaitRobotTaskIdle timeout={}ms", __FUNCTION__, __LINE__, timeout);
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout);

        for (;;)
        {
            auto snap = hr::robot::RobotStateCache::Instance().GetState();
            if (snap.valid)
            {
                if (!IsBusy(snap.active_task))
                {
                    // 终端态则清掉，便于下次 Execute
                    if (snap.active_task.has_active && IsTerminal(snap.active_task.status))
                    {
                        if (snap.active_task.status == hr::robot::ActiveTaskStatus::Failed)
                        {
                            // 失败时清除任务，并带回臂侧错误码
                            LERROR("FUN {} robot task failed err={}", __FUNCTION__, snap.active_task.robot_task_error);
                            bool cleared = false;
                            hr::robot::RobotZmqClient::Instance().ClearActiveTask(cleared);
                            return {snap.active_task.robot_task_error != 0 ? snap.active_task.robot_task_error : -1,
                                    "robot task failed"};
                        }
                        // 正常结束时清除任务；清除失败只打警告
                        bool cleared = false;
                        auto [crc, cmsg] = hr::robot::RobotZmqClient::Instance().ClearActiveTask(cleared);
                        if (crc != 0)
                        {
                            LWARN("FUN {} clear after idle: {} ({})", __FUNCTION__, cmsg, crc);
                        }
                    }
                    LINFO("FUN {} L {} WaitRobotTaskIdle OK", __FUNCTION__, __LINE__);
                    return {0, {}};
                }
            }

            if (std::chrono::steady_clock::now() >= deadline)
            {
                LERROR("FUN {} WaitRobotTaskIdle timeout", __FUNCTION__);
                return {hr::error::HR_TIMEOUT_CODE, "wait robot idle timeout"};
            }
            // 缓存还没拉到第一帧时，会一直睡 50ms 再看
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }

    std::pair<int, std::string> ActionRobot::GetRobotVariable(std::string param, uint64_t timeout)
    {
        (void)timeout;
        if (param.empty())
        {
            LERROR("FUN {} empty param, expect variable name", __FUNCTION__);
            return {hr::error::HR_CMD_NOT_EXIST, "param expect variable name"};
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
            return {hr::error::HR_CMD_NOT_EXIST, "param expect name=value"};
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

        bool cleared = false;
        LINFO("FUN {} L {} ClearRobotActiveTask", __FUNCTION__, __LINE__);
        auto [rc, msg] = hr::robot::RobotZmqClient::Instance().ClearActiveTask(cleared);
        LINFO("FUN {} L {} ClearRobotActiveTask done rc={} cleared={} msg={}", __FUNCTION__, __LINE__, rc, cleared,
              msg);
        return {rc, msg};
    }
}
