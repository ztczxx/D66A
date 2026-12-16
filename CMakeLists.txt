set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

cmake_minimum_required(VERSION 3.12)

project(uav_project)

# 生成 compile_commands.json，供 clangd / Cursor 跳转与错误提示
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# 构建三方库
include(ExternalProject)



# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -g")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

# 三方库路径 需要单独编译后使用
set(THIRD_PARTY ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

include(ThirdParty.cmake)

# Set CMake policies to avoid warnings
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)
endif()
if(POLICY CMP0148)
  cmake_policy(SET CMP0148 NEW)
endif()


# 库
option(ZLIB_BUILD_EXAMPLES "Enable Zlib Examples" OFF)
add_subdirectory(libs/zlib-1.3.1 EXCLUDE_FROM_ALL)
set(ZLIB_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/libs/zlib-1.3.1)

add_subdirectory(libs/boost-1.89.0 EXCLUDE_FROM_ALL)

# 设置 Boost 相关变量（须指向含 boost/ 的根目录，供 thrift 找头文件）
set(BOOST_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/libs/boost-1.89.0")
set(Boost_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/libs/boost-1.89.0")
set(Boost_INCLUDE_DIRS "${CMAKE_CURRENT_SOURCE_DIR}/libs/boost-1.89.0")
set(Boost_FOUND TRUE)

# Thrift 选项必须在 add_subdirectory(thrift) 之前
set(BUILD_TESTING OFF CACHE BOOL "Disable Thrift tests" FORCE)
set(BUILD_COMPILER ON CACHE BOOL "Enable Thrift compiler build" FORCE)
set(BUILD_TUTORIALS OFF CACHE BOOL "Disable Thrift tutorials" FORCE)
set(BUILD_C_GLIB OFF CACHE BOOL "Disable C GLib build" FORCE)
set(BUILD_JAVA OFF CACHE BOOL "Disable Java build" FORCE)
set(BUILD_JAVASCRIPT OFF CACHE BOOL "Disable JavaScript build" FORCE)
set(BUILD_KOTLIN OFF CACHE BOOL "Disable Kotlin build" FORCE)
set(BUILD_NODEJS OFF CACHE BOOL "Disable NodeJS build" FORCE)
set(BUILD_PYTHON OFF CACHE BOOL "Disable Python build" FORCE)
set(WITH_TESTS OFF CACHE BOOL "Disable Thrift tests" FORCE)
set(WITH_QT5 OFF CACHE BOOL "Disable Qt5 support" FORCE)
set(WITH_ZLIB OFF CACHE BOOL "Disable zlib support" FORCE)
set(WITH_OPENSSL OFF CACHE BOOL "Disable OpenSSL support" FORCE)
set(WITH_LIBEVENT OFF CACHE BOOL "Disable libevent support" FORCE)
set(BUILD_CPP ON CACHE BOOL "Enable C++ library build" FORCE)

add_subdirectory(libs/thrift-0.22.0 EXCLUDE_FROM_ALL)

add_subdirectory(libs/yaml-cpp-0.8.0 EXCLUDE_FROM_ALL)
add_subdirectory(libs/spdlog-1.15.3 EXCLUDE_FROM_ALL)

set(ZMQ_BUILD_TESTS OFF CACHE BOOL "关闭 tests" FORCE)
add_subdirectory(libs/libzmq-4.3.5 EXCLUDE_FROM_ALL)

set(CPPZMQ_BUILD_TESTS OFF CACHE BOOL "关闭 tests" FORCE)
add_subdirectory(libs/cppzmq-4.11.0 EXCLUDE_FROM_ALL)

# 添加hiredis子目录（静态库链进 redis++ .so 时必须 -fPIC）
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
add_subdirectory(libs/hiredis-1.3.0 EXCLUDE_FROM_ALL)
set_target_properties(hiredis PROPERTIES POSITION_INDEPENDENT_CODE ON)

# 设置hiredis变量，供redis-plus-plus查找
set(HIREDIS_HEADER ${CMAKE_CURRENT_SOURCE_DIR}/libs CACHE PATH "hiredis header path" FORCE)
set(HIREDIS_LIB hiredis CACHE STRING "hiredis library" FORCE)

# 创建hiredis_static别名，指向hiredis库
add_library(hiredis_static ALIAS hiredis)

# 配置redis-plus-plus使用本地hiredis
set(REDIS_PLUS_PLUS_HIREDIS_LIBS hiredis_static CACHE STRING "hiredis library" FORCE)
set(REDIS_PLUS_PLUS_BUILD_TEST OFF CACHE BOOL "关闭 test" FORCE)
set(REDIS_PLUS_PLUS_BUILD_STATIC OFF CACHE BOOL "关闭 test" FORCE)
add_subdirectory(libs/redis-plus-plus-1.3.15 EXCLUDE_FROM_ALL)

# set(gRPC_DOWNLOAD_ARCHIVES OFF CACHE BOOL "Download archives for empty 3rd party directories" FORCE)
# add_subdirectory(libs/grpc)


add_subdirectory(libs/abseil-cpp-20250814.0 EXCLUDE_FROM_ALL)


set(protobuf_INSTALL OFF CACHE BOOL "Install protobufprotobuf binaries and files" FORCE)
set(protobuf_BUILD_TESTS OFF CACHE BOOL "Build protobuf tests" FORCE)
set(protobuf_BUILD_CONFORMANCE OFF CACHE BOOL "Build protobufconformance tests" FORCE)
set(protobuf_BUILD_EXAMPLES OFF CACHE BOOL "Build protobuf examples" FORCE)
set(protobuf_BUILD_PROTOBUF_BINARIES ON CACHE BOOL "Build protobuf protobuf libraries and protoc compiler" FORCE)
set(protobuf_BUILD_PROTOC_BINARIES ON CACHE BOOL    "Build protobuf libprotoc and protoc compiler" FORCE)
set(protobuf_BUILD_LIBPROTOC OFF CACHE BOOL "Build protobuf libprotoc" FORCE)
set(protobuf_BUILD_LIBUPB ON CACHE BOOL "Build protobuf libupb" FORCE)
set(protobuf_DISABLE_RTTI OFF CACHE BOOL "Remove protobuf runtime type information in the binaries" FORCE)
set(protobuf_TEST_XML_OUTDIR OFF CACHE BOOL "Output protobuf directory for XML logs from tests." "")
set(protobuf_ALLOW_CCACHE OFF CACHE BOOL "Adjust protobuf build flags to allow for ccache support." FORCE)
set(protobuf_FORCE_FETCH_DEPENDENCIES OFF CACHE BOOL "Force protobuf all dependencies to be downloaded from GitHub.  Local installations will be ignored." FORCE)
set(protobuf_LOCAL_DEPENDENCIES_ONLY ON CACHE BOOL "Prevent protobuf downloading any dependencies from GitHub. If this option is set, the dependency must be available locally as an installed package." FORCE)

# add_definitions(-DUPB_BOOTSTRAP_STAGE=0)
add_subdirectory(libs/protobuf-32.1 EXCLUDE_FROM_ALL)

# elibot_message：ZMQ 控制协议 codec + control_messages.proto
# 构建期用本仓 protoc 生成 .pb.cc/.h（与 elit 同原理），必须在 protobuf 之后
add_subdirectory(libs/elibot_message)

# # Disable static code analysis to avoid clang tools warnings
# set(ENABLE_CLANG_TIDY OFF CACHE BOOL "Disable clang-tidy" FORCE)

# # Disable Thrift uninstall target to avoid conflict with yaml-cpp
# set(SKIP_INSTALL_THRIFT ON CACHE BOOL "Skip Thrift installation targets" FORCE)


include_directories(
    ${CMAKE_CURRENT_SOURCE_DIR}/libs/boost-1.89.0
)





set(THRIFT_INCLUDE_DIR 
    ${CMAKE_CURRENT_SOURCE_DIR}/libs/thrift-0.22.0/lib/cpp/src
    ${CMAKE_CURRENT_BINARY_DIR}/libs/thrift-0.22.0
)


set(LIBXML2_WITH_PYTHON OFF CACHE BOOL "Disable Python bindings" FORCE)
add_subdirectory(libs/libxml2-2.15.0 EXCLUDE_FROM_ALL)

# add_subdirectory(libs/libxml++ EXCLUDE_FROM_ALL)


# 应用
add_subdirectory(app)
