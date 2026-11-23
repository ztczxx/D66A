#pragma once
#include <cstdint>
#include <string>
#include <yaml-cpp/yaml.h>

namespace hr::config
{
    class Cache
    {
    private:
        std::string _host;
        int _port;
        std::string _password;
        int _db;
        int64_t _socket_timeout_ms;
        std::size_t _pool_size;
        int64_t _pool_wait_timeout_ms;
        int64_t _pool_connection_lifetime_sec;

    public:
        Cache() = delete;
        Cache(const YAML::Node &node);

        const std::string &Host() const { return _host; }
        int Port() const { return _port; }
        const std::string &Password() const { return _password; };
        int Db() const { return _db; }
        int64_t SocketTimeoutMs() const { return _socket_timeout_ms; }
        std::size_t PoolSize() const { return _pool_size; }
        int64_t PoolWaitTimeoutMs() const { return _pool_wait_timeout_ms; }
        int64_t PoolConnectionLifetimeSec() const { return _pool_connection_lifetime_sec; }
    };
}
