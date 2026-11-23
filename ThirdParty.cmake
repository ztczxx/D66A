# libmodbus
ExternalProject_Add(
    libmodbus
    # 不下载，使用本地源码
    DOWNLOAD_COMMAND ""
    # 本地第三方库源码路径
    SOURCE_DIR ${THIRD_PARTY}/libmodbus
    PREFIX ${THIRD_PARTY}/libmodbus/build
    # 配置命令，可根据实际情况修改
    CONFIGURE_COMMAND  ${THIRD_PARTY}/libmodbus/configure # --prefix=${THIRD_PARTY}/libmodbus-install
    # 编译命令，可根据实际情况修改
    BUILD_COMMAND make -j10
    # 安装命令，可根据实际情况修改
    INSTALL_COMMAND "" #make install
    BUILD_IN_SOURCE 1
)
ExternalProject_Get_Property(libmodbus BINARY_DIR)
ExternalProject_Get_Property(libmodbus SOURCE_DIR)
set(LIBMODBUS_INCLUDE_DIR ${SOURCE_DIR}/src)
set(LIBMODBUS_LIB_DIR ${BINARY_DIR}/src/.libs)

# # libthrift
# ExternalProject_Add(
#     libthrift
#     # 不下载，使用本地源码
#     DOWNLOAD_COMMAND ""
#     # 本地第三方库源码路径
#     SOURCE_DIR ${THIRD_PARTY}/thrift
#     PREFIX ${THIRD_PARTY}/thrift/build
#     # 配置命令，可根据实际情况修改
#     CONFIGURE_COMMAND  ${THIRD_PARTY}/thrift/bootstrap.sh && ${THIRD_PARTY}/thrift/configure --without-py3 --without-python
#     # 编译命令，可根据实际情况修改
#     BUILD_COMMAND make -j10
#     # 安装命令，可根据实际情况修改
#     INSTALL_COMMAND "" #make install
#     BUILD_IN_SOURCE 1
# )
# ExternalProject_Get_Property(libthrift BINARY_DIR)
# ExternalProject_Get_Property(libthrift SOURCE_DIR)
# set(LIBTHRIFT_INCLUDE_DIR ${SOURCE_DIR}/lib/cpp/src)
# set(LIBTHRIFT_LIB_DIR ${BINARY_DIR}/lib/cpp/.libs)


# # liblua
# ExternalProject_Add(
#     liblua
#     # 不下载，使用本地源码
#     DOWNLOAD_COMMAND ""
#     # 本地第三方库源码路径
#     SOURCE_DIR ${THIRD_PARTY}/lua
#     PREFIX ${THIRD_PARTY}/lua/build
#     # 配置命令，可根据实际情况修改
#     CONFIGURE_COMMAND  ""
#     # 编译命令，可根据实际情况修改
#     BUILD_COMMAND make -j10
#     # 安装命令，可根据实际情况修改
#     INSTALL_COMMAND "" #make install
#     BUILD_IN_SOURCE 1
# )
# ExternalProject_Get_Property(liblua BINARY_DIR)
# ExternalProject_Get_Property(liblua SOURCE_DIR)
# set(LIBLUA_INCLUDE_DIR ${SOURCE_DIR}/src)
# set(LIBLUA_LIB_DIR ${BINARY_DIR}/src)

## libsqlite
#ExternalProject_Add(
#    libsqlite
#    # 不下载，使用本地源码
#    DOWNLOAD_COMMAND ""
#    # 本地第三方库源码路径
#    SOURCE_DIR ${THIRD_PARTY}/sqlite
#    PREFIX ${THIRD_PARTY}/sqlite/build
#    # 配置命令，可根据实际情况修改
#    CONFIGURE_COMMAND  ${THIRD_PARTY}/sqlite/configure
#    # 编译命令，可根据实际情况修改
#    BUILD_COMMAND make -j10
#    # 安装命令，可根据实际情况修改
#    INSTALL_COMMAND "" #make install
#    BUILD_IN_SOURCE 1
#)
#ExternalProject_Get_Property(libsqlite BINARY_DIR)
#ExternalProject_Get_Property(libsqlite SOURCE_DIR)
#set(LIBSQLITE_INCLUDE_DIR ${SOURCE_DIR})
#set(LIBSQLITE_LIB_DIR ${BINARY_DIR})


# # libz
# ExternalProject_Add(
#     libz
#     # 不下载，使用本地源码
#     DOWNLOAD_COMMAND ""
#     # 本地第三方库源码路径
#     SOURCE_DIR ${THIRD_PARTY}/zlib
#     PREFIX ${THIRD_PARTY}/zlib/build
#     # 配置命令，可根据实际情况修改
#     CONFIGURE_COMMAND  ${THIRD_PARTY}/zlib/configure
#     # 编译命令，可根据实际情况修改
#     BUILD_COMMAND make -j10
#     # 安装命令，可根据实际情况修改
#     INSTALL_COMMAND "" #make install
#     BUILD_IN_SOURCE 1
# )
# ExternalProject_Get_Property(libz BINARY_DIR)
# ExternalProject_Get_Property(libz SOURCE_DIR)
# set(ZLIB_INCLUDE_DIR ${SOURCE_DIR})
# set(ZLIB_LIBRARY ${BINARY_DIR}/libz.so)
 
