#include "hr_control_board.hpp"
#include <stdexcept>
#include <iostream>
#include <memory>
namespace hr::device
{

    std::pair<bool, int> ControlBoard::SetDO(const std::string &&port_name, bool value)
    {
        return SetDO(port_name, value);
    }
    std::pair<bool, int> ControlBoard::SetDO(const std::string &port_name, bool value)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        try
        {
            auto port = _config_ptr->coils.ports.at(port_name);
            std::pair<bool, int> result = _SetSlaveAddress();
            if (!result.first)
            {
                return result;
            }
            return _modbus_rtu_ptr->WriteSingleCoil(port.index, value);
        }
        catch (const std::exception &e)
        {
            throw std::invalid_argument("ControlBoard::SetDO Name (" + port_name + ") not find port: ");
        }
    }
    std::pair<bool, int> ControlBoard::SetDO(uint16_t index, bool value)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        return _modbus_rtu_ptr->WriteSingleCoil(index, value);

    }
    std::pair<bool, int> ControlBoard::ReadDO(const std::string &&port_name, bool &value)
    {
        return ReadDO(port_name, value);
    }
    std::pair<bool, int> ControlBoard::ReadDO(const std::string &port_name, bool &value)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        try
        {
            auto port = _config_ptr->coils.ports.at(port_name);
            std::pair<bool, int> result = _SetSlaveAddress();
            if (!result.first)
            {
                return result;
            }
            return _modbus_rtu_ptr->ReadSingleCoil(port.index, value);
        }
        catch (const std::exception &e)
        {
            throw std::invalid_argument("ControlBoard::ReadDO Name (" + port_name + ") not find port: ");
        }
    }
    std::pair<bool, int> ControlBoard::ReadDO(std::vector<bool> &values)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        std::shared_ptr<bool[]> values_tmp = std::shared_ptr<bool[]>(new bool[_config_ptr->coils.port_count]);
        result = _modbus_rtu_ptr->ReadMultipleCoils(_config_ptr->coils.base_address, _config_ptr->coils.port_count, values_tmp.get());
        if (!result.first)
        {
            return result;
        }
        values.clear();
        values.resize(_config_ptr->coils.port_count);
        for (int i = 0; i < _config_ptr->coils.port_count; i++)
        {
            values[i] = values_tmp[i];
        }
        return result;
    }
    std::pair<bool, int> ControlBoard::ReadDI(const std::string &&port_name, bool &value)
    {
        return ReadDI(port_name, value);
    }
    std::pair<bool, int> ControlBoard::ReadDI(const std::string &port_name, bool &value)
    {
        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        try
        {
            auto port = _config_ptr->discrete_inputs.ports.at(port_name);
            std::pair<bool, int> result = _SetSlaveAddress();
            if (!result.first)
            {
                return result;
            }
            return _modbus_rtu_ptr->ReadSingleDiscreteInput(port.index, value);
        }
        catch (const std::exception &e)
        {
            throw std::invalid_argument("ControlBoard::ReadDI Name (" + port_name + ") not find port: ");
        }
    }
    std::pair<bool, int> ControlBoard::ReadDI(std::vector<bool> &values)
    {

        std::lock_guard<std::mutex> lck(*_modbus_rtu_ptr->GetMutex());
        std::pair<bool, int> result = _SetSlaveAddress();
        if (!result.first)
        {
            return result;
        }
        std::shared_ptr<bool[]> values_tmp = std::shared_ptr<bool[]>(new bool[_config_ptr->discrete_inputs.port_count]);

        result = _modbus_rtu_ptr->ReadMultipleDiscreteInputs(_config_ptr->discrete_inputs.base_address, _config_ptr->discrete_inputs.port_count, values_tmp.get());
        if (!result.first)
        {
            return result;
        }
        values.clear();
        values.resize(_config_ptr->discrete_inputs.port_count);
        for (int i = 0; i < _config_ptr->discrete_inputs.port_count; i++)
        {
            values[i] = values_tmp[i];
        }
        return result;
    }
    std::pair<bool, int> ControlBoard::ReadInput(const std::string &&register_name, uint16_t &value)
    {
        return ReadInput(register_name, value);
    }
    std::pair<bool, int> ControlBoard::ReadInput(const std::string &register_name, uint16_t &value)
    {
        std::lock_guard lck(*_modbus_rtu_ptr->GetMutex());
        try
        {
            auto reg = _config_ptr->input_registers.registers.at(register_name);
            std::pair<bool, int> result = _SetSlaveAddress();
            if (!result.first)
            {
                return result;
            }
            if (reg.size != 1)
            {
                goto EXCEPTION;
            }
            // 读取输入寄存器
            return _modbus_rtu_ptr->ReadInputRegisters(reg.register_index, 1, &value);
        }
        catch (const std::exception &e)
        {
            throw std::invalid_argument("ControlBoard::ReadInput Name (" + register_name + ") not find register : ");
        }

    EXCEPTION:
        throw std::invalid_argument("ControlBoard::ReadInput Register size must be 1");
    }
    std::pair<bool, int> ControlBoard::ReadInput(const std::string &&register_name, std::vector<uint16_t> &values)
    {
        return ReadInput(register_name, values);
    }
    std::pair<bool, int> ControlBoard::ReadInput(const std::string &register_name, std::vector<uint16_t> &values)
    {
        std::lock_guard lck(*_modbus_rtu_ptr->GetMutex());
        try
        {
            auto reg = _config_ptr->input_registers.registers.at(register_name);
            std::pair<bool, int> result = _SetSlaveAddress();
            if (!result.first)
            {
                return result;
            }
            values.clear();
            values.resize(reg.size);
            // 读取输入寄存器
            return _modbus_rtu_ptr->ReadInputRegisters(reg.register_index, reg.size, values.data());
        }
        catch (const std::exception &e)
        {
            throw std::invalid_argument("ControlBoard::ReadInput Name (" + register_name + ") not find register : ");
        }
    }
    std::pair<bool, int> ControlBoard::ReadInput(const std::string &register_name, int32_t &values, ByteOrder byte_order)
    {
        std::lock_guard lck(*_modbus_rtu_ptr->GetMutex());
        try
        {
            auto reg = _config_ptr->input_registers.registers.at(register_name);
            std::pair<bool, int> result = _SetSlaveAddress();
            if (!result.first)
            {
                return result;
            }

            if (reg.size != 2)
            {
                goto EXCEPTION;
            }
            std::shared_ptr<uint16_t[]> values_tmp = std::shared_ptr<uint16_t[]>(new uint16_t[reg.size]);
            // 读取输入寄存器
            result = _modbus_rtu_ptr->ReadInputRegisters(reg.register_index, reg.size, values_tmp.get());
            if (!result.first)
            {
                return result;
            }

            if (byte_order == ByteOrder::BigEndian)
            {
                values = (values_tmp[0] << 16) | values_tmp[1];
            }
            else
            {
                values = (values_tmp[1] << 16) | values_tmp[0];
            }

            return result;
        }
        catch (const std::exception &e)
        {
            throw std::invalid_argument("ControlBoard::ReadInput Name (" + register_name + ") not find register : ");
        }
    EXCEPTION:
        throw std::invalid_argument("ControlBoard::ReadInput Register size must be 2");
    }

}