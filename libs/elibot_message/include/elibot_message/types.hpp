#pragma once
#include <cstdint>

namespace elibot_message {

enum class MessageType : uint8_t {
    kEcho                      = 0x01,
    kRequestExecuteRobotTask   = 0x10,
    kExecuteRobotTaskReply     = 0x11,
    kRequestRobotState         = 0x14,
    kRobotStateReply           = 0x15,
    kRequestControlGripper     = 0x16,
    kControlGripperReply       = 0x17,
    kRequestQueryActiveTask    = 0x18,
    kQueryActiveTaskReply      = 0x19,
    kRequestClearActiveTask    = 0x1A,
    kClearActiveTaskReply      = 0x1B,
    kRequestGetVariableValue   = 0x1C,
    kGetVariableValueReply     = 0x1D,
    kRequestSetVariableValue   = 0x1E,
    kSetVariableValueReply     = 0x1F,
    kError                     = 0xFF,
};

enum class ErrorCode : int32_t {
    kUnknownType      = 1,
    kBadFrameCount    = 2,
    kParseError       = 3,
    kHandlerException = 4,
    kTaskBusy         = 5,
};

}  // namespace elibot_message