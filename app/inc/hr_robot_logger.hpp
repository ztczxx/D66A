#ifndef __HR_ROBOT_LOGGER_HPP__
#define __HR_ROBOT_LOGGER_HPP__

#include "hr_logger.hpp"

// 机械臂相关源文件：原 LINFO 位置继续打控制台和 action.log，并额外写入 robot.log
#undef LINFO
#define LINFO(...) LRINFO(__VA_ARGS__)
#undef LDEBUG
#define LDEBUG(...) LRDEBUG(__VA_ARGS__)
#undef LWARN
#define LWARN(...) LRWARN(__VA_ARGS__)
#undef LERROR
#define LERROR(...) LRERROR(__VA_ARGS__)
#undef LCRIT
#define LCRIT(...) LRCRIT(__VA_ARGS__)
#undef LTRACE
#define LTRACE(...) LRTRACE(__VA_ARGS__)

#endif // __HR_ROBOT_LOGGER_HPP__
