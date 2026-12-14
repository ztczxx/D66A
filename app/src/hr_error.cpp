#include "hr_error.hpp"
#include <cstring>

namespace hr::error
{

    std::string GetCnErrorString(int code)
    {
        static std::unordered_map<int, std::string> error_map = {
            {HR_TIMEOUT_CODE, "超时"},
            {HR_STOP_SIGNAL_CODE, "停止信号"},
            {HR_LOCK_NOT_EXIST, "锁不存在"},
            {HR_CMD_NOT_EXIST, "执行命令不存在"},
            {HR_SUCCESS_CODE, "成功"},
            {HR_ROBOT_PROXY_DISABLED, "机械臂代理未启用"},
            {HR_ROBOT_ZMQ_NOT_READY, "机械臂ZMQ未就绪"},
            {HR_ROBOT_ZMQ_SEND_FAILED, "机械臂ZMQ发送失败"},
            {HR_ROBOT_ZMQ_RECV_TIMEOUT, "机械臂ZMQ接收超时"},
            {HR_ROBOT_REPLY_PARSE_FAILED, "机械臂应答解析失败"},
            {HR_ROBOT_STATE_INVALID, "机械臂状态无效或离线"},
            {HR_ROBOT_MODE_NOT_ALLOWED, "机械臂模式不允许"},
            {HR_ROBOT_TASK_STATUS_NOT_ALLOWED, "机械臂任务状态不允许"},
            {HR_ROBOT_TASK_BUSY, "机械臂任务忙碌"},
            {HR_ROBOT_TASK_FAILED, "机械臂任务执行失败"},
            {HR_ROBOT_CONFIG_MISSING, "机械臂配置缺失"},
            {HR_ROBOT_TASK_MISSING, "机械臂任务或变量缺失"},
            {HR_ROBOT_VARIABLE_MISMATCH, "机械臂变量与配置不一致"},
            {HR_ROBOT_VARIABLE_PARSE_FAILED, "机械臂变量解析失败"},
            {HR_ROBOT_SPORT_TYPE_UNSUPPORTED, "机械臂运动类型不支持"},
            {HR_ROBOT_PARAM_INVALID, "机械臂参数无效"},
            {HR_ROBOT_WAIT_POS_TIMEOUT, "等待机械臂到位超时"},
            {HR_ROBOT_WAIT_IDLE_TIMEOUT, "等待机械臂空闲超时"},
            {HR_ROBOT_WAIT_SAFE_TIMEOUT, "等待机械臂安全点超时"},
            {HR_ROBOT_INTERNAL_ERROR, "机械臂内部错误"},
            {HR_ROBOT_UNSAFE_RETURN_ORIGIN, "机械臂回准备点不安全"},
            {HR_EMBXILFUN, "非法功能"},
            {HR_EMBXILADD, "非法数据地址"},
            {HR_EMBXILVAL, "非法数据值"},
            {HR_EMBXSFAIL, "从机设备或服务器故障"},
            {HR_EMBXACK, "确认"},
            {HR_EMBXSBUSY, "从机设备或服务器忙"},
            {HR_EMBXNACK, "未确认"},
            {HR_EMBXMEMPAR, "内存奇偶校验错误"},
            {HR_EMBXGPATH, "网关路径不可用"},
            {HR_EMBXGTAR, "目标设备失败响应"},
            {HR_EMBBADCRC, "CRC校验错误"},
            {HR_EMBBADDATA, "无效数据"},
            {HR_EMBBADEXC, "无效异常代码"},
            {HR_EMBMDATA, "太多数据"},
            {HR_EMBBADSLAVE, "响应不是来自请求的从机"},
        };

        auto it = error_map.find(code);
        if (it != error_map.end())
        {
            return it->second;
        }
        return strerror(code);
    }
}