#pragma once
#include <thread>
#include <functional>
#include <unordered_map>
#include <memory>
#include "hr_command_thread.hpp"
#include "hr_config.hpp"
namespace hr::thread
{
    class ThreadFactory
    {
    private:
        static std::unordered_map<std::string, std::thread> _threads;
        ThreadFactory() = delete;

    public:
        static void Start();
    };
}