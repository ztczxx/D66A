#pragma once
#include <unordered_map>
#include <string>
#include <cerrno>
namespace hr::error
{
    constexpr int HR_CODE_BASE = 312345678; // 错误码基数
    constexpr int HR_MODBUS_ENOBASE = 112345678;
    constexpr int HR_ROBOT_CODE_BASE = 212345678; // 机械臂错误码基数

    constexpr int HR_STOP_SIGNAL_CODE = HR_CODE_BASE + 1;       // 停止信号
    constexpr int HR_LOCK_NOT_EXIST = HR_CODE_BASE + 2;         // 锁不存在
    constexpr int HR_CMD_NOT_EXIST = HR_CODE_BASE + 3;          // 子命令不存在
    constexpr int HR_TIMEOUT_CODE = HR_CODE_BASE + 4;           // 超时
    constexpr int HR_OUT_TOLERANCE_CODE = HR_CODE_BASE + 5;     // 超限
    constexpr int HR_OUT_POSITION_CODE = HR_CODE_BASE + 6;      // 条件不满足 检查位置有误
    constexpr int HR_SERVO_NOT_RUNNING_CODE = HR_CODE_BASE + 7; // 伺服未运行
    constexpr int HR_SUCCESS_CODE = 0;                          // 成功

    // 机械臂错误码
    constexpr int HR_ROBOT_PROXY_DISABLED = HR_ROBOT_CODE_BASE + 1;           // 79 机械臂代理未启用
    constexpr int HR_ROBOT_ZMQ_NOT_READY = HR_ROBOT_CODE_BASE + 2;            // 80 ZMQ 未就绪
    constexpr int HR_ROBOT_ZMQ_SEND_FAILED = HR_ROBOT_CODE_BASE + 3;          // 81 ZMQ 发送失败
    constexpr int HR_ROBOT_ZMQ_RECV_TIMEOUT = HR_ROBOT_CODE_BASE + 4;         // 82 ZMQ 接收超时
    constexpr int HR_ROBOT_REPLY_PARSE_FAILED = HR_ROBOT_CODE_BASE + 5;       // 83 应答解析失败
    constexpr int HR_ROBOT_STATE_INVALID = HR_ROBOT_CODE_BASE + 6;            // 84 状态缓存无效/离线
    constexpr int HR_ROBOT_MODE_NOT_ALLOWED = HR_ROBOT_CODE_BASE + 7;         // 85 机器人模式不允许
    constexpr int HR_ROBOT_TASK_STATUS_NOT_ALLOWED = HR_ROBOT_CODE_BASE + 8;  // 86 任务状态不允许
    constexpr int HR_ROBOT_TASK_BUSY = HR_ROBOT_CODE_BASE + 9;                // 87 任务忙碌
    constexpr int HR_ROBOT_TASK_FAILED = HR_ROBOT_CODE_BASE + 10;             // 88 任务执行失败
    constexpr int HR_ROBOT_CONFIG_MISSING = HR_ROBOT_CODE_BASE + 11;          // 89 配置缺失
    constexpr int HR_ROBOT_TASK_MISSING = HR_ROBOT_CODE_BASE + 12;            // 90 任务/路径/变量缺失
    constexpr int HR_ROBOT_VARIABLE_MISMATCH = HR_ROBOT_CODE_BASE + 13;       // 91 变量与配置不一致
    constexpr int HR_ROBOT_VARIABLE_PARSE_FAILED = HR_ROBOT_CODE_BASE + 14;   // 92 变量解析失败
    constexpr int HR_ROBOT_SPORT_TYPE_UNSUPPORTED = HR_ROBOT_CODE_BASE + 15;  // 93 运动类型不支持
    constexpr int HR_ROBOT_PARAM_INVALID = HR_ROBOT_CODE_BASE + 16;           // 94 参数无效
    constexpr int HR_ROBOT_WAIT_POS_TIMEOUT = HR_ROBOT_CODE_BASE + 17;        // 95 等待到位超时
    constexpr int HR_ROBOT_WAIT_IDLE_TIMEOUT = HR_ROBOT_CODE_BASE + 18;       // 96 等待空闲超时
    constexpr int HR_ROBOT_WAIT_SAFE_TIMEOUT = HR_ROBOT_CODE_BASE + 19;       // 97 等待安全点超时
    constexpr int HR_ROBOT_INTERNAL_ERROR = HR_ROBOT_CODE_BASE + 20;          // 98 内部/序列化等异常
    constexpr int HR_ROBOT_UNSAFE_RETURN_ORIGIN = HR_ROBOT_CODE_BASE + 21;    // 212345699 回准备点不安全（安全窗判断失败）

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