#include "hr_robot_zmq_client.hpp"

#include "hr_logger.hpp"
#include "hr_error.hpp"

#include <elibot_message/codec.hpp>
#include <elibot_message/types.hpp>
#include <control_messages.pb.h>

#include <zmq.hpp>
#include <zmq_addon.hpp>

#include <chrono>
#include <vector>

namespace hr::robot
{
    namespace
    {
        ActiveTaskStatus ToActiveStatus(elibot_control::TaskStatus s)
        {
            switch (s)
            {
            case elibot_control::PENDING:
                return ActiveTaskStatus::Pending;
            case elibot_control::RUNNING:
                return ActiveTaskStatus::Running;
            case elibot_control::COMPLETED:
                return ActiveTaskStatus::Completed;
            case elibot_control::FAILED:
                return ActiveTaskStatus::Failed;
            default:
                return ActiveTaskStatus::Unspecified;
            }
        }

        std::string FrameToString(const zmq::message_t &m)
        {
            return std::string(static_cast<const char *>(m.data()), m.size());
        }
    }

    RobotZmqClient &RobotZmqClient::Instance()
    {
        static RobotZmqClient inst;
        return inst;
    }

    RobotZmqClient::~RobotZmqClient()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        CloseUnlocked();
    }

    void RobotZmqClient::CloseUnlocked()
    {
        if (sock_ != nullptr)
        {
            delete static_cast<zmq::socket_t *>(sock_);
            sock_ = nullptr;
        }
        if (ctx_ != nullptr)
        {
            delete static_cast<zmq::context_t *>(ctx_);
            ctx_ = nullptr;
        }
        ready_ = false;
    }

    bool RobotZmqClient::EnsureSocketUnlocked()
    {
        if (endpoint_.empty())
        {
            return false;
        }
        if (sock_ != nullptr && ctx_ != nullptr)
        {
            return true;
        }
        CloseUnlocked();
        try
        {
            auto *ctx = new zmq::context_t(1);
            auto *sock = new zmq::socket_t(*ctx, zmq::socket_type::req);
            sock->set(zmq::sockopt::rcvtimeo, recv_timeout_ms_);
            sock->set(zmq::sockopt::linger, 0);
            sock->connect(endpoint_);
            ctx_ = ctx;
            sock_ = sock;
            ready_ = true;
            return true;
        }
        catch (const std::exception &e)
        {
            LERROR("RobotZmqClient connect failed ({}): {}", endpoint_, e.what());
            CloseUnlocked();
            return false;
        }
    }

    bool RobotZmqClient::Init(const std::string &endpoint, int recv_timeout_ms)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        CloseUnlocked();
        endpoint_ = endpoint;
        recv_timeout_ms_ = recv_timeout_ms > 0 ? recv_timeout_ms : 1000;
        return EnsureSocketUnlocked();
    }

    bool RobotZmqClient::IsReady() const
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return ready_;
    }

    std::pair<int, std::string> RobotZmqClient::Request(uint8_t req_type, const std::string &req_payload,
                                                       uint8_t expect_reply_type, std::string &reply_payload)
    {
        if (!EnsureSocketUnlocked())
        {
            return {hr::error::HR_CMD_NOT_EXIST, "robot zmq not ready"};
        }

        auto *sock = static_cast<zmq::socket_t *>(sock_);
        std::vector<std::string> send_str;
        elibot_message::serialize_multipart(static_cast<elibot_message::MessageType>(req_type),
                                            req_payload, send_str);

        try
        {
            std::vector<zmq::message_t> send_zmq;
            send_zmq.reserve(send_str.size());
            for (const auto &s : send_str)
            {
                send_zmq.emplace_back(s.data(), s.size());
            }
            if (!zmq::send_multipart(*sock, send_zmq))
            {
                CloseUnlocked();
                return {hr::error::HR_TIMEOUT_CODE, "zmq send failed"};
            }

            std::vector<zmq::message_t> recv_frames;
            auto ret = zmq::recv_multipart(*sock, std::back_inserter(recv_frames));
            if (!ret)
            {
                // REQ 超时后 socket 需重建
                CloseUnlocked();
                return {hr::error::HR_TIMEOUT_CODE, "zmq recv timeout"};
            }

            std::vector<std::string> str_frames;
            str_frames.reserve(recv_frames.size());
            for (const auto &f : recv_frames)
            {
                str_frames.push_back(FrameToString(f));
            }

            elibot_message::MessageType reply_type{};
            if (elibot_message::parse_multipart(str_frames, reply_type, reply_payload))
            {
                return {hr::error::HR_CMD_NOT_EXIST, "reply parse failed"};
            }

            if (reply_type == elibot_message::MessageType::kError)
            {
                elibot_control::ErrorReply err;
                if (err.ParseFromString(reply_payload))
                {
                    return {err.code() != 0 ? err.code() : -1, err.message()};
                }
                return {-1, "ErrorReply parse failed"};
            }

            if (static_cast<uint8_t>(reply_type) != expect_reply_type)
            {
                return {-1, "unexpected reply type"};
            }
            return {0, {}};
        }
        catch (const std::exception &e)
        {
            CloseUnlocked();
            return {-1, e.what()};
        }
    }

    std::pair<int, std::string> RobotZmqClient::FetchState(RobotStateSnapshot &out)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        out = RobotStateSnapshot{};

        elibot_control::RequestQueryRobotState state_req;
        std::string state_payload;
        if (!state_req.SerializeToString(&state_payload))
        {
            return {-1, "serialize RequestQueryRobotState failed"};
        }
        std::string state_reply_raw;
        auto [rc, msg] = Request(static_cast<uint8_t>(elibot_message::MessageType::kRequestRobotState),
                                 state_payload,
                                 static_cast<uint8_t>(elibot_message::MessageType::kRobotStateReply),
                                 state_reply_raw);
        if (rc != 0)
        {
            return {rc, msg};
        }

        elibot_control::RobotStateReply state_reply;
        if (!state_reply.ParseFromString(state_reply_raw))
        {
            return {-1, "RobotStateReply parse failed"};
        }

        if (state_reply.has_pose())
        {
            RobotPose pose;
            pose.timestamp = state_reply.pose().timestamp();
            for (int i = 0; i < state_reply.pose().joint_positions_size() && i < 6; ++i)
            {
                pose.joint_positions[static_cast<size_t>(i)] = state_reply.pose().joint_positions(i);
            }
            for (int i = 0; i < state_reply.pose().tcp_pose_size() && i < 6; ++i)
            {
                pose.tcp_pose[static_cast<size_t>(i)] = state_reply.pose().tcp_pose(i);
            }
            out.pose = pose;
        }
        if (state_reply.has_robot_mode())
        {
            out.robot_mode = state_reply.robot_mode();
        }
        if (state_reply.has_task_status())
        {
            out.task_status = state_reply.task_status();
        }

        elibot_control::RequestQueryActiveTask active_req;
        std::string active_payload;
        if (!active_req.SerializeToString(&active_payload))
        {
            return {-1, "serialize RequestQueryActiveTask failed"};
        }
        std::string active_reply_raw;
        auto [rc2, msg2] = Request(static_cast<uint8_t>(elibot_message::MessageType::kRequestQueryActiveTask),
                                   active_payload,
                                   static_cast<uint8_t>(elibot_message::MessageType::kQueryActiveTaskReply),
                                   active_reply_raw);
        if (rc2 != 0)
        {
            return {rc2, msg2};
        }

        elibot_control::QueryActiveTaskReply active_reply;
        if (!active_reply.ParseFromString(active_reply_raw))
        {
            return {-1, "QueryActiveTaskReply parse failed"};
        }

        out.active_task.has_active = active_reply.has_active();
        out.active_task.task_id = active_reply.task_id();
        out.active_task.status = ToActiveStatus(active_reply.status());
        out.active_task.path = active_reply.path();
        out.active_task.message = active_reply.message();
        out.active_task.robot_task_error = active_reply.robot_task_error();
        out.valid = true;
        out.updated_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                             std::chrono::system_clock::now().time_since_epoch())
                             .count();
        return {0, {}};
    }

    std::pair<int, std::string> RobotZmqClient::ExecuteRobotTask(const std::string &task_id,
                                                                const std::string &task_path)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        elibot_control::RequestExecuteRobotTask req;
        req.set_task_id(task_id);
        req.set_robot_task_path(task_path);
        std::string payload;
        if (!req.SerializeToString(&payload))
        {
            return {-1, "serialize RequestExecuteRobotTask failed"};
        }
        std::string reply_raw;
        auto [rc, msg] = Request(static_cast<uint8_t>(elibot_message::MessageType::kRequestExecuteRobotTask),
                                 payload,
                                 static_cast<uint8_t>(elibot_message::MessageType::kExecuteRobotTaskReply),
                                 reply_raw);
        if (rc != 0)
        {
            return {rc, msg};
        }
        elibot_control::ExecuteRobotTaskReply reply;
        if (!reply.ParseFromString(reply_raw))
        {
            return {-1, "ExecuteRobotTaskReply parse failed"};
        }
        if (!reply.accepted())
        {
            return {-1, "execute task not accepted"};
        }
        return {0, {}};
    }

    std::pair<int, std::string> RobotZmqClient::QueryActiveTask(ActiveTaskSnapshot &out)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        elibot_control::RequestQueryActiveTask req;
        std::string payload;
        if (!req.SerializeToString(&payload))
        {
            return {-1, "serialize RequestQueryActiveTask failed"};
        }
        std::string reply_raw;
        auto [rc, msg] = Request(static_cast<uint8_t>(elibot_message::MessageType::kRequestQueryActiveTask),
                                 payload,
                                 static_cast<uint8_t>(elibot_message::MessageType::kQueryActiveTaskReply),
                                 reply_raw);
        if (rc != 0)
        {
            return {rc, msg};
        }
        elibot_control::QueryActiveTaskReply reply;
        if (!reply.ParseFromString(reply_raw))
        {
            return {-1, "QueryActiveTaskReply parse failed"};
        }
        out.has_active = reply.has_active();
        out.task_id = reply.task_id();
        out.status = ToActiveStatus(reply.status());
        out.path = reply.path();
        out.message = reply.message();
        out.robot_task_error = reply.robot_task_error();
        return {0, {}};
    }

    std::pair<int, std::string> RobotZmqClient::ClearActiveTask(bool &cleared)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        elibot_control::RequestClearActiveTask req;
        std::string payload;
        if (!req.SerializeToString(&payload))
        {
            return {-1, "serialize RequestClearActiveTask failed"};
        }
        std::string reply_raw;
        auto [rc, msg] = Request(static_cast<uint8_t>(elibot_message::MessageType::kRequestClearActiveTask),
                                 payload,
                                 static_cast<uint8_t>(elibot_message::MessageType::kClearActiveTaskReply),
                                 reply_raw);
        if (rc != 0)
        {
            return {rc, msg};
        }
        elibot_control::ClearActiveTaskReply reply;
        if (!reply.ParseFromString(reply_raw))
        {
            return {-1, "ClearActiveTaskReply parse failed"};
        }
        cleared = reply.cleared();
        if (!cleared)
        {
            return {-1, reply.rejected_reason().empty() ? "clear active task rejected" : reply.rejected_reason()};
        }
        return {0, {}};
    }

    std::pair<int, std::string> RobotZmqClient::SetVariableValue(const std::string &name, const std::string &value)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        elibot_control::RequestSetVariableValue req;
        req.set_name(name);
        req.set_value(value);
        std::string payload;
        if (!req.SerializeToString(&payload))
        {
            return {-1, "serialize RequestSetVariableValue failed"};
        }
        std::string reply_raw;
        auto [rc, msg] = Request(static_cast<uint8_t>(elibot_message::MessageType::kRequestSetVariableValue),
                                 payload,
                                 static_cast<uint8_t>(elibot_message::MessageType::kSetVariableValueReply),
                                 reply_raw);
        if (rc != 0)
        {
            return {rc, msg};
        }
        elibot_control::SetVariableValueReply reply;
        if (!reply.ParseFromString(reply_raw))
        {
            return {-1, "SetVariableValueReply parse failed"};
        }
        if (reply.has_ret() && reply.ret() != 0)
        {
            const std::string err = reply.has_error_msg() ? reply.error_msg() : "set variable failed";
            return {reply.ret(), err};
        }
        return {0, {}};
    }
}
