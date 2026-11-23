#include "hr_modbus_rtu_air_conditioning.hpp"
#include "hr_air_conditioning.hpp"
#include <unordered_map>
#include <functional>
#include "air_conditioning_util.hpp"
#include <fstream>
#include <iostream>
#include "hr_store.hpp"
#include "hr_logger.hpp"

namespace hr::device
{

    // 设置制冷点
    std::pair<bool, int> AirConditioningUtil::SetCoolingTemperature(std::shared_ptr<hr::device::AirConditioning> air_conditioning, uint16_t temperature, uint8_t retry_count)
    {
        int retry_num = 0;
        uint16_t differential = 0;
        // // 读取回差
        // RETRY_DIFF:
        //     auto result = air_conditioning->ReadTemperatureDifferential(differential);
        //     if (!result.first)
        //     {
        //         if (retry_num++ >= retry_count)
        //         {
        //             return result;
        //         }
        //         usleep(1000 * 100);
        //         goto RETRY_DIFF;
        //     }
        //     usleep(1000 * 500);
        uint16_t tmp_temperature = temperature - (differential);//-1;
        retry_num = 0;
        std::ofstream file("SetCoolingTemperature.txt");
    RETRY_COOLING:
        // 设置制冷点
        auto result = air_conditioning->SetCoolingTemperature(tmp_temperature * 10);
        if (!result.first)
        {
            if (retry_num++ >= retry_count)
            {
                file << "设置制冷点" << tmp_temperature << "结果是" << result.first << " code is:" << result.second << std::endl;
                return result;
            }
            usleep(1000 * 200);
            goto RETRY_COOLING;
        }

        file << "设置制冷点" << tmp_temperature << "结果是" << result.first << " code is:" << result.second << std::endl;

        file.close();

        return result;
    }

    std::pair<bool, int> AirConditioningUtil::SetHeatingTemperature(std::shared_ptr<hr::device::AirConditioning> air_conditioning, uint16_t temperature, uint8_t retry_count)
    {
        int retry_num = 0;
        uint16_t differential = 5;
        uint16_t us = 0;

        // std::ofstream file("0x404.txt");
        // if (!file.is_open())
        // {
        //     std::cerr << "无法打开文件" << std::endl;
        //     return std::make_pair(false, -1);
        // }
        // 读取回差
        // RETRY_DIFF:
        //     auto result = air_conditioning->ReadTemperatureDifferential(differential);
        //     if (!result.first)
        //     {
        //         if (retry_num++ >= retry_count)
        //         {
        //             // file << "读回差失败次数:" << retry_num << std::endl;
        //             // file.close();
        //             return result;
        //         }
        //         usleep(1000 * 100);
        //         // file << "读回差失败次数:" << retry_num << std::endl;
        //         goto RETRY_DIFF;
        //     }
        //     // file << "读回差成功结果是:" << differential << std::endl;
        //     usleep(1000 * 500);
        //     retry_num = 0;

        auto read_us = [&]() -> std::pair<bool, int>
        {
            int retry_num = 0;
            std::pair<bool, int> result;
            do
            {
                // 读取us
                result = air_conditioning->ReadUs(us);
                if (result.first)
                {
                    return result;
                }
                usleep(1000 * 500);
            } while (retry_num++ < retry_count);
            return result;
        };

        auto set_begin = [&]() -> std::pair<bool, int>
        {
            int retry_num = 0;
            std::pair<bool, int> result;
            do
            {
                // 设置制热起点
                result = air_conditioning->SetHeatingTemperature(temperature);
                if (result.first)
                {
                    return result;
                }
                usleep(1000 * 500);
            } while (retry_num++ < retry_count);
            return result;
        };

        auto set_end = [&]() -> std::pair<bool, int>
        {
            int retry_num = 0;
            std::pair<bool, int> result;
            do
            {
                result = air_conditioning->SetHeatingTemperatureEnd(temperature, differential);
                if (result.first)
                {
                    return result;
                }
                usleep(1000 * 500);
            } while (retry_num++ < retry_count);
            return result;
        };


        // 打开文件 
        std::ofstream file("llllll.log");

        file << "" << std::endl;

        // 读取us
        auto result = read_us();
        if (!result.first)
        {
            file << "读取US失败" << std::endl;
            return result;
        }

        file << "读取US成功结果是:" << us << std::endl;

        if (temperature < us)
        {
            result = set_begin();
            if (!result.first)
            {
                file << "设置制热开始温度失败" << std::endl;
                return result;
            }
            file << "设置制热开始温度成功 code is:" << result.second << std::endl;
            result = set_end();
            if (!result.first)
            {
                file << "设置制热结束温度失败" << std::endl;
                return result;
            }
            file << "设置制热结束温度成功 code is:" << result.second << std::endl;
        }
        else
        {
            result = set_end();
            if (!result.first)
            {
                file << "设置制热结束温度失败" << std::endl;
                return result;
            }
            file << "设置制热结束温度成功 code is:" << result.second << std::endl;
            result = set_begin();
            if (!result.first)
            {
                file << "设置制热开始温度失败" << std::endl;
                return result;
            }
            file << "设置制热开始温度成功 code is:" << result.second << std::endl;
        }
        file.close();

        return result;
    }
}
