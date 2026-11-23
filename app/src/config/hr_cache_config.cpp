#include "hr_cache_config.hpp"

namespace hr::config
{
    Cache::Cache(const YAML::Node &node)
    {
        _host = node["host"].as<std::string>();
        _port = node["port"].as<int>();
        _password = node["password"].as<std::string>();
        _db = node["db"].as<int>();
        _socket_timeout_ms = node["socket_timeout_ms"].as<int64_t>();
        _pool_size = node["pool_size"].as<std::size_t>();
        _pool_wait_timeout_ms = node["pool_wait_timeout_ms"].as<int64_t>();
        _pool_connection_lifetime_sec = node["pool_connection_lifetime_sec"].as<int64_t>();
    }

}