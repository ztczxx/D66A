#pragma once

namespace hr::thread
{
    // 周期经 ZMQ 拉取机械臂状态并写入 RobotStateCache（仿伺服监控线程）
    int RobotZmqMonitor();
}
