#include "hr_robot_state_cache.hpp"

namespace hr::robot
{
    RobotStateCache &RobotStateCache::Instance()
    {
        static RobotStateCache inst;
        return inst;
    }

    void RobotStateCache::SetState(const RobotStateSnapshot &snapshot)
    {
        std::lock_guard<std::mutex> lk(mutex_);
        state_ = snapshot;
    }

    RobotStateSnapshot RobotStateCache::GetState() const
    {
        std::lock_guard<std::mutex> lk(mutex_);
        return state_;
    }

    void RobotStateCache::Clear()
    {
        std::lock_guard<std::mutex> lk(mutex_);
        state_ = RobotStateSnapshot{};
    }
}
