#pragma once
#include <cstdint>
#include <string>
#include <system_error>
#include <vector>

#include "elibot_message/types.hpp"

namespace elibot_message {

std::error_code parse_multipart(const std::vector<std::string>& frames,
                                MessageType& type,
                                std::string& payload);

void serialize_multipart(MessageType type,
                          const std::string& payload,
                          std::vector<std::string>& frames);

void make_error_reply(ErrorCode code,
                     const std::string& message,
                     std::string& payload);

}  // namespace elibot_message