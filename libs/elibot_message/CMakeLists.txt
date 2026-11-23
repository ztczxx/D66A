cmake_minimum_required(VERSION 3.16)
project(elibot_message LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 依赖根工程已 add_subdirectory(protobuf)，需有 protoc 目标
if(NOT TARGET protoc AND NOT TARGET protobuf::protoc)
    message(FATAL_ERROR "elibot_message requires protoc target (enable protobuf_BUILD_PROTOC_BINARIES and build protoc)")
endif()

# 生成 proto 到 build/libs/elibot_message/generated_proto/
set(ELIBOT_MESSAGE_PROTO_DIR ${CMAKE_CURRENT_BINARY_DIR}/generated_proto)
set(ELIBOT_MESSAGE_PB_CC ${ELIBOT_MESSAGE_PROTO_DIR}/control_messages.pb.cc)
set(ELIBOT_MESSAGE_PB_H  ${ELIBOT_MESSAGE_PROTO_DIR}/control_messages.pb.h)

# 实际可执行文件目标名是 protoc（protobuf::protoc 多为 ALIAS）
set(_ELIBOT_PROTOC_EXE protoc)

add_custom_command(
    OUTPUT ${ELIBOT_MESSAGE_PB_CC} ${ELIBOT_MESSAGE_PB_H}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${ELIBOT_MESSAGE_PROTO_DIR}
    COMMAND $<TARGET_FILE:${_ELIBOT_PROTOC_EXE}>
        --proto_path=${CMAKE_CURRENT_SOURCE_DIR}/src
        --cpp_out=${ELIBOT_MESSAGE_PROTO_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/src/control_messages.proto
    DEPENDS
        ${CMAKE_CURRENT_SOURCE_DIR}/src/control_messages.proto
        ${_ELIBOT_PROTOC_EXE}
    COMMENT "elibot_message: protoc on control_messages.proto"
    VERBATIM
)

add_custom_target(elibot_message_proto DEPENDS ${ELIBOT_MESSAGE_PB_CC} ${ELIBOT_MESSAGE_PB_H})

add_library(elibot_message_codec STATIC
    src/codec.cpp
    ${ELIBOT_MESSAGE_PB_CC}
)
add_dependencies(elibot_message_codec elibot_message_proto)
target_include_directories(elibot_message_codec PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${ELIBOT_MESSAGE_PROTO_DIR}
)
# 与 main_app 一致链完整 libprotobuf（proto 虽标了 LITE_RUNTIME，full runtime 可用）
target_link_libraries(elibot_message_codec PUBLIC
    libprotobuf
)
add_library(elibot_message::codec ALIAS elibot_message_codec)
