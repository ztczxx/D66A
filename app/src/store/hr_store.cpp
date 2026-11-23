#include "hr_store.hpp"

#include "hr_cache_config.hpp"
#include "hr_config.hpp"
namespace hr::store
{

    std::shared_ptr<Cache> StoreFactory::_cache;
    std::shared_ptr<State> StoreFactory::_state;

    std::pair<bool, std::string> StoreFactory::_InitCache()
    {
        // 获得伺服配置
        auto cache_config = hr::config::ConfigFactory::GetCache();
        hr::store::Cache::Config config{
            host : cache_config->Host(),
            port : cache_config->Port(),
            password : cache_config->Password(),
            db : cache_config->Db(),
            socket_timeout_ms : cache_config->SocketTimeoutMs(),
            pool_size : cache_config->PoolSize(),
            pool_wait_timeout_ms : cache_config->PoolWaitTimeoutMs(),
            pool_connection_lifetime_sec : cache_config->PoolConnectionLifetimeSec()
        };

        _cache = std::make_shared<Cache>(config);

        return std::make_pair(true, "");
    }

    std::pair<bool, std::string> StoreFactory::_InitState()
    {
        _state = std::make_shared<State>();
        return std::make_pair(true, "");
    }

    std::pair<bool, std::string> StoreFactory::Init()
    {
        std::pair<bool, std::string> result;
        // 初始化modbus_rtu设备
        result = _InitCache();
        if (result.first == false)
        {
            result.second = "Init cache failed: " + result.second;
            return result;
        }
        result = _InitState();
        if (result.first == false)
        {
            result.second = "Init state failed: " + result.second;
            return result;
        }
        return std::make_pair(true, "");
    }
}