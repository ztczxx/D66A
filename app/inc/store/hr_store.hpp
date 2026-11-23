#pragma once
#include "hr_store.hpp"
#include "hr_cache.hpp"
#include "hr_state.hpp"

namespace hr::store
{
    class StoreFactory
    {
    private:
        static std::shared_ptr<Cache> _cache;
        static std::shared_ptr<State> _state;
        static std::pair<bool, std::string> _InitCache();
        static std::pair<bool, std::string> _InitState();

    public:
        StoreFactory() = delete;

        // 初始化设备
        static std::pair<bool, std::string> Init();

        static std::shared_ptr<Cache> GetCache()
        {
            return _cache;
        }

        static std::shared_ptr<State> GetState()
        {
            return _state;
        }
    };

}