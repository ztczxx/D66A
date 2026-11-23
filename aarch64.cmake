# cmake -DCMAKE_TOOLCHAIN_FILE=../toolchains/aarch64-linux-gnu.cmake




# aarch64-linux-gnu.cmake
# 适用于目标平台为 aarch64 的 Linux 系统

# 设置目标系统
set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

# 设置交叉编译器（确保在你的 PATH 中）
set(CMAKE_C_COMPILER   aarch64-none-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER aarch64-none-linux-gnu-g++)

# 可选：设置目标系统的根文件系统路径（用于查找库和头文件）
# set(CMAKE_SYSROOT /path/to/target/rootfs)

# 可选：设置查找根路径（如果你手动指定了库路径）
# set(CMAKE_FIND_ROOT_PATH /path/to/target/rootfs)

# 控制 find_* 命令的行为
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)