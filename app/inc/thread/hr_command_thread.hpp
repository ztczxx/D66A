#ifndef __HR_COMMAND_THREAD_HPP__
#define __HR_COMMAND_THREAD_HPP__
#include <cstdint>

#include <string>

namespace hr::thread
{

    int CommandTask(std::string &bind_address, int context_num);
    int CommandService(std::string &address, int port);

}

#endif // __HR_COMMAND_THREAD_HPP__