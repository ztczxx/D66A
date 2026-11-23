#include "hr_modbus_rtu.hpp"
#include <exception>
#include <vector>
#include <stdexcept>
#include <iostream>
#include <chrono>
// #include <format>
#include "boost/date_time/posix_time/posix_time.hpp"
namespace hr::device
{

    void print_time_err(){
        // using namespace boost::posix_time;
        // ptime now = microsec_clock::local_time();
        // std::string ts = to_iso_extended_string(now);
        // std::cout << std::endl << ts << std::endl;
    }
    

    std::pair<bool, int> ModbusRtu::_AutoReadTimeout(int reg_count)
    {
        // SetDebug(true);
        // 从机处理延时常量
        const unsigned long slave_process_time_us = 50 * 1000;
        // 接收缓存延时
        const unsigned long receive_buffer_time_us = 50 * 1000;
        //  发送完命令需要的时间单位是ms 从机地址：1字节 功能码：1字节　起始地址：2字节　寄存器数量：2字节　CRC校验：2字节
        unsigned long send_time_us = 80.00 * 1000.00 * 1000.00 / _config_ptr->baud;
        // 接收命令需要的时间单位是ms 从机地址：1字节 功能码：1字节 字节计数：1字节 寄存器数据：N字节 CRC校验：2字节
        unsigned long receive_time_us = (50L + reg_count * 20) * 1000.00 * 1000.00 / _config_ptr->baud;
        unsigned long time = 0;
        // 发送时间加处理延时就是接收到第一包的时间
        time = send_time_us + slave_process_time_us + 50 * 1000;
        if (modbus_set_indication_timeout(_ctx, time / (1000 * 1000), time % (1000 * 1000)) == -1)
        {
            return std::make_pair(false, errno);
        }
        time = 15 * 1000;
        // 字节间传输时间给了一个固定的数
        if (modbus_set_byte_timeout(_ctx, time / (1000 * 1000), time % (1000 * 1000)) == -1)
        {
            return std::make_pair(false, errno);
        }
        time = send_time_us + slave_process_time_us + receive_time_us + receive_buffer_time_us;
        // 整体超时是　发送数据时间　从机处理时间　接收数据时间　还有接收缓存延时
        if (modbus_set_response_timeout(_ctx, time / (1000 * 1000), time % (1000 * 1000)) == -1)
        {
            return std::make_pair(false, errno);
        }

        return std::make_pair(true, 0);
    }

    std::pair<bool, int> ModbusRtu::_AutoWriteTimeout(int reg_count)
    {

        // 从机处理延时常量
        const unsigned long slave_process_time_us = 50 * 1000;
        // 接收缓存延时
        const unsigned long receive_buffer_time_us = 50 * 1000;
        //  发送完命令需要的时间单位是ms 从机地址：1字节　功能码：1字节　起始地址：2字节　寄存器数量：2字节　字节计数：1字节　寄存器数据：N字节　CRC校验：2字节
        unsigned long send_time_us = (90L + reg_count * 20) * 1000.00 * 1000.00 / _config_ptr->baud;
        // 接收命令需要的时间单位是ms 从机地址：1字节 功能码：1字节 起始地址：2字节 寄存器数量：2字节 CRC校验：2字节
        unsigned long receive_time_us = 80.00 * 1000.00 * 1000.00 / _config_ptr->baud;
        unsigned long time = 0;
        // 发送时间加处理延时就是接收到第一包的时间
        time = send_time_us + slave_process_time_us + 50 * 1000;
        if (modbus_set_indication_timeout(_ctx, time / (1000 * 1000), time % (1000 * 1000)) == -1)
        {
            return std::make_pair(false, errno);
        }
        time = 15 * 1000;
        // 字节间传输时间给了一个固定的数
        if (modbus_set_byte_timeout(_ctx, time / (1000 * 1000), time % (1000 * 1000)) == -1)
        {
            return std::make_pair(false, errno);
        }
        time = send_time_us + slave_process_time_us + receive_time_us + receive_buffer_time_us;
        // 整体超时是　发送数据时间　从机处理时间　接收数据时间　还有接收缓存延时
        if (modbus_set_response_timeout(_ctx, time / (1000 * 1000), time % (1000 * 1000)) == -1)
        {
            return std::make_pair(false, errno);
        }

        return std::make_pair(true, 0);
    }
    ModbusRtu::ModbusRtu(const Config &config)
    {
        _ctx = modbus_new_rtu(config.device.c_str(), config.baud, config.parity, config.data_bits, config.stop_bits); // 串口设备路径、波特率等参数
        if (_ctx == nullptr)
        {
            throw std::invalid_argument("modbus_new_rtu failed (" + config.device + ")");
        }
        _config_ptr = std::make_shared<Config>(config);
        _mutex_ptr = std::make_shared<std::mutex>();
        modbus_set_debug(_ctx, true);
        // modbus_set_error_recovery(_ctx, MODBUS_ERROR_RECOVERY_PROTOCOL);
    }

    std::pair<bool, int> ModbusRtu::Connect()
    {

        if (modbus_connect(_ctx) == -1)
        {
            modbus_free(_ctx);
            _ctx = nullptr;
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    std::pair<bool, int> ModbusRtu::SetDebug(bool enable)
    {
        if (modbus_set_debug(_ctx, enable) == -1)
        {
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    std::pair<bool, int> ModbusRtu::SetTimeouts(Timeout &timeout)
    {
        // modbus_set_byte_timeout
        // 控制接收数据时字节之间的最大间隔时间
        // 在接收响应数据时，如果两个字节之间的间隔超过这个时间，就认为数据包接收完成
        // 这个设置对于检测数据帧的结束很重要
        // 在RTU模式下特别重要，因为RTU模式使用字节间时间间隔来判断帧的开始和结束
        // modbus_set_indication_timeout
        // 这是一个特殊的超时设置，用于服务器（从设备）模式
        // 控制服务器在接收到请求后，准备响应数据的最大允许时间
        // 如果服务器需要一些时间来处理请求（例如，读取传感器数据），这个超时设置就很重要
        // modbus_set_response_timeout
        // 这是最基本的超时设置
        // 控制等待从设备完整响应的最大时间
        // 从发送请求到接收到完整响应的最大允许时间
        // 如果在这个时间内没有收到完整响应，就会认为通信失败

        if (modbus_set_response_timeout(_ctx, timeout.response_timeout / 1000, (timeout.response_timeout % 1000) * 1000) == -1 ||
            modbus_set_byte_timeout(_ctx, timeout.byte_timeout / 1000, (timeout.byte_timeout % 1000) * 1000) == -1 ||
            modbus_set_indication_timeout(_ctx, timeout.indication_timeout / 1000, (timeout.indication_timeout % 1000) * 1000) == -1)
        {
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    // 设置从机地址
    std::pair<bool, int> ModbusRtu::SetSlaveAddress(int slave_id)
    {

        if (modbus_set_slave(_ctx, slave_id) == -1)
        {
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    void ModbusRtu::Close()
    {

        modbus_close(_ctx);
    }

    ModbusRtu::~ModbusRtu()
    {

        if (_ctx != nullptr)
        {
            modbus_close(_ctx);
            modbus_free(_ctx);
        }
    }

    // 读输入寄存器
    std::pair<bool, int> ModbusRtu::ReadInputRegisters(uint16_t addr, uint16_t num_registers, uint16_t *values, Timeout timeout)
    {

        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        print_time_err();
        modbus_flush(_ctx);

        if (modbus_read_input_registers(_ctx, addr, num_registers, values) == -1)
        {
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    // 写单个寄存器
    std::pair<bool, int> ModbusRtu::WriteSingleRegister(uint16_t addr, uint16_t value, Timeout timeout)
    {

        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        print_time_err();
        modbus_flush(_ctx);
        if (modbus_write_register(_ctx, addr, value) == -1)
        {
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    // 写多个寄存器
    std::pair<bool, int> ModbusRtu::WriteMultipleRegisters(uint16_t addr, const uint16_t *values, uint16_t num_registers, Timeout timeout)
    {

        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        print_time_err();
        modbus_flush(_ctx);
        if (modbus_write_registers(_ctx, addr, num_registers, values) == -1)
        {
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    // 读单个寄存器
    std::pair<bool, int> ModbusRtu::ReadSingleRegister(uint16_t addr, uint16_t &value, Timeout timeout)
    {

        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        uint16_t reg_value;
        print_time_err();
        modbus_flush(_ctx);
        if (modbus_read_registers(_ctx, addr, 1, &reg_value) == -1)
        {
            return std::make_pair(false, errno);
        }
        value = reg_value;
        return std::make_pair(true, 0);
    }

    // 读多个寄存器
    std::pair<bool, int> ModbusRtu::ReadMultipleRegisters(uint16_t addr, uint16_t num_registers, uint16_t *values, Timeout timeout)
    {

        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        print_time_err();
        modbus_flush(_ctx);
        if (modbus_read_registers(_ctx, addr, num_registers, values) == -1)
        {
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    // 写单个线圈
    std::pair<bool, int> ModbusRtu::WriteSingleCoil(uint16_t addr, bool value, Timeout timeout)
    {

        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        print_time_err();
        modbus_flush(_ctx);
        if (modbus_write_bit(_ctx, addr, value ? 1 : 0) == -1)
        {
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    // 写多个线圈
    std::pair<bool, int> ModbusRtu::WriteMultipleCoils(uint16_t addr, const bool *values, uint16_t num_coils, Timeout timeout)
    {

        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }

        std::vector<uint8_t> bits(num_coils);
        for (uint16_t i = 0; i < num_coils; ++i)
        {
            bits[i] = values[i] ? 1 : 0;
        }
        print_time_err();
        modbus_flush(_ctx);
        if (modbus_write_bits(_ctx, addr, num_coils, bits.data()) == -1)
        {
            return std::make_pair(false, errno);
        }
        return std::make_pair(true, 0);
    }

    // 读单个线圈
    std::pair<bool, int> ModbusRtu::ReadSingleCoil(uint16_t addr, bool &value, Timeout timeout)
    {

        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        uint8_t coil_value;
        print_time_err();
        modbus_flush(_ctx);
        if (modbus_read_bits(_ctx, addr, 1, &coil_value) == -1)
        {
            return std::make_pair(false, errno);
        }
        value = coil_value != 0;
        return std::make_pair(true, 0);
    }

    // 读多个线圈
    std::pair<bool, int> ModbusRtu::ReadMultipleCoils(uint16_t addr, uint16_t num_coils, bool *values, Timeout timeout)
    {

        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        std::vector<uint8_t> bits(num_coils);
        print_time_err();
        modbus_flush(_ctx);
        if (modbus_read_bits(_ctx, addr, num_coils, bits.data()) == -1)
        {
            return std::make_pair(false, errno);
        }
        for (uint16_t i = 0; i < num_coils; ++i)
        {
            values[i] = bits[i] != 0;
        }
        return std::make_pair(true, 0);
    }

    // 读单个离散输入
    std::pair<bool, int> ModbusRtu::ReadSingleDiscreteInput(uint16_t addr, bool &value, Timeout timeout)
    {
        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        print_time_err();
        modbus_flush(_ctx);
        uint8_t val = 0;
        if (modbus_read_input_bits(_ctx, addr, 1, &val) == -1)
        {
            return std::make_pair(false, errno);
        }
        value = val != 0;
        return std::make_pair(true, 0);
    }
    // 读多个离散输入
    std::pair<bool, int> ModbusRtu::ReadMultipleDiscreteInputs(uint16_t addr, uint16_t num_inputs, bool *values, Timeout timeout)
    {
        std::pair<bool, int> res = SetTimeouts(timeout);
        if (res.first == false)
        {
            return res;
        }
        std::vector<uint8_t> bits(num_inputs);
        print_time_err();
        modbus_flush(_ctx);
        if (modbus_read_input_bits(_ctx, addr, num_inputs, bits.data()) == -1)
        {
            return std::make_pair(false, errno);
        }
        for (uint16_t i = 0; i < num_inputs; ++i)
        {
            values[i] = bits[i] != 0;
        }
        return std::make_pair(true, 0);
    }

}
