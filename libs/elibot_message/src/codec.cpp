#include "elibot_message/codec.hpp"
#include "control_messages.pb.h"

#include <system_error>

namespace elibot_message {

std::error_code parse_multipart(const std::vector<std::string>& frames,
                                MessageType& type,
                                std::string& payload) {
    if (frames.size() != 2) {
        return std::error_code(EINVAL, std::system_category());
    }
    if (frames[0].size() != 1) {
        return std::error_code(EINVAL, std::system_category());
    }
    type = static_cast<MessageType>(static_cast<uint8_t>(frames[0][0]));
    payload = frames[1];
    return {};
}

void serialize_multipart(MessageType type,
                          const std::string& payload,
                          std::vector<std::string>& frames) {
    frames.clear();
    frames.reserve(2);
    const uint8_t type_byte = static_cast<uint8_t>(type);
    frames.emplace_back(reinterpret_cast<const char*>(&type_byte), 1);
    frames.push_back(payload);
}

void make_error_reply(ErrorCode code,
                     const std::string& message,
                     std::string& payload) {
    elibot_control::ErrorReply reply;
    reply.set_code(static_cast<int32_t>(code));
    reply.set_message(message);
    const bool ok = reply.SerializeToString(&payload);
    (void)ok;
}

}  // namespace elibot_message
