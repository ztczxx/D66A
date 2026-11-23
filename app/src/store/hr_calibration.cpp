#include "hr_calibration.hpp"
#include <cstdint>
namespace hr::store
{
    int32_t CalibrationStore::y_calibration_value = 0;
    int32_t CalibrationStore::z_calibration_value = 0;
    int32_t CalibrationStore::GetYCalibrationValue()
    {
        return y_calibration_value;
    }
    void CalibrationStore::SetYCalibrationValue(int32_t value)
    {
        y_calibration_value = value;
    }
    
    int32_t CalibrationStore::GetZCalibrationValue()
    {
        return z_calibration_value;
    }
    void CalibrationStore::SetZCalibrationValue(int32_t value)
    {
        z_calibration_value = value;
    }
}
