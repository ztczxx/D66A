#pragma once
#include <unordered_map>
#include <string>
#include <cerrno>
namespace hr::error
{
    constexpr int HR_CODE_BASE = 312345678; // 错误码基数
    constexpr int HR_MODBUS_ENOBASE = 112345678;

    constexpr int HR_STOP_SIGNAL_CODE = HR_CODE_BASE + 1;       // 停止信号
    constexpr int HR_LOCK_NOT_EXIST = HR_CODE_BASE + 2;         // 锁不存在
    constexpr int HR_CMD_NOT_EXIST = HR_CODE_BASE + 3;          // 子命令不存在
    constexpr int HR_TIMEOUT_CODE = HR_CODE_BASE + 4;           // 超时
    constexpr int HR_OUT_TOLERANCE_CODE = HR_CODE_BASE + 5;     // 超限
    constexpr int HR_OUT_POSITION_CODE = HR_CODE_BASE + 6;      // 条件不满足 检查位置有误
    constexpr int HR_SERVO_NOT_RUNNING_CODE = HR_CODE_BASE + 7; // 伺服未运行
    constexpr int HR_SUCCESS_CODE = 0;                          // 成功

    // modbus error code
    constexpr int HR_EMBXILFUN = (HR_MODBUS_ENOBASE + 1);
    constexpr int HR_EMBXILADD = (HR_MODBUS_ENOBASE + 2);
    constexpr int HR_EMBXILVAL = (HR_MODBUS_ENOBASE + 3);
    constexpr int HR_EMBXSFAIL = (HR_MODBUS_ENOBASE + 4);
    constexpr int HR_EMBXACK = (HR_MODBUS_ENOBASE + 5);
    constexpr int HR_EMBXSBUSY = (HR_MODBUS_ENOBASE + 6);
    constexpr int HR_EMBXNACK = (HR_MODBUS_ENOBASE + 7);
    constexpr int HR_EMBXMEMPAR = (HR_MODBUS_ENOBASE + 8);
    constexpr int HR_EMBXGPATH = (HR_MODBUS_ENOBASE + 9);
    constexpr int HR_EMBXGTAR = (HR_MODBUS_ENOBASE + 10);
    constexpr int HR_EMBBADCRC = (HR_EMBXGTAR + 1);
    constexpr int HR_EMBBADDATA = (HR_EMBXGTAR + 2);
    constexpr int HR_EMBBADEXC = (HR_EMBXGTAR + 3);
    constexpr int HR_EMBUNKEXC = (HR_EMBXGTAR + 4);
    constexpr int HR_EMBMDATA = (HR_EMBXGTAR + 5);
    constexpr int HR_EMBBADSLAVE = (HR_EMBXGTAR + 6);

    std::string GetCnErrorString(int code);

}