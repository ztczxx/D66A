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