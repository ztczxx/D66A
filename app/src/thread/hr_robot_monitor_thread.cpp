#include "hr_robot_monitor_thread.hpp"

#include "hr_config.hpp"
#include "hr_robot_logger.hpp"
#include "hr_robot_state_cache.hpp"
#include "hr_robot_zmq_client.hpp"

#include <chrono>
#include <thread>

namespace hr::thread
{
    // 周期经 ZMQ 拉机械臂状态写入缓存；配置关闭则直接退出
    int RobotZmqMonitor()
    {
        auto cfg = hr::config::ConfigFactory::GetRobotProxy();
        // 未加载或 enabled=false 时不占着线程空转
        if (!cfg || !cfg->Enabled())
        {
            LINFO("RobotZmqMonitor disabled (robot_proxy.enabled=false or missing)");
            return 0;
        }

        // 先连一次；失败不退出，下面循环里会重试
        auto &client = hr::robot::RobotZmqClient::Instance();
        if (!client.Init(cfg->Endpoint(), static_cast<int>(cfg->RecvTimeoutMs())))
        {
            LERROR("RobotZmqMonitor: initial connect failed, will retry in loop");
        }

        // 周期非法时用 100ms；截止时间从当前时刻起算
        const auto cycle = std::chrono::milliseconds(cfg->PollCycleMs() > 0 ? cfg->PollCycleMs() : 100);
        const uint32_t retry_count = cfg->RetryCount() > 0 ? cfg->RetryCount() : 1;
        uint32_t fail_streak = 0;
        auto next_deadline = std::chrono::steady_clock::now();

        while (true)
        {
            next_deadline += cycle;

            // 超时或异常会拆掉 socket，这里发现未就绪就重连
            if (!client.IsReady())
            {
                client.Init(cfg->Endpoint(), static_cast<int>(cfg->RecvTimeoutMs()));
            }

            // 成功写入缓存；连续失败 retry_count 次才清空，避免单次超时把 Wait 打成离线
            hr::robot::RobotStateSnapshot snap;
            auto [rc, msg] = client.FetchState(snap);
            if (rc == 0)
            {
                fail_streak = 0;
                hr::robot::RobotStateCache::Instance().SetState(snap);
            }
            else
            {
                ++fail_streak;
                LERROR("RobotZmqMonitor fetch failed: {} ({}) streak={}/{}", msg, rc, fail_streak, retry_count);
                if (fail_streak >= retry_count)
                {
                    hr::robot::RobotStateCache::Instance().Clear();
                    fail_streak = retry_count;
                }
            }

            // 本轮耗时未超过周期就睡到截止点；超时则把截止点拉回现在，避免连续补跑
            const auto now = std::chrono::steady_clock::now();
            if (now < next_deadline)
            {
                std::this_thread::sleep_for(next_deadline - now);
            }
            else
            {
                next_deadline = now;
            }
        }
    }
}
