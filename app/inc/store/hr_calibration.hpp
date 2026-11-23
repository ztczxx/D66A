#pragma once
#include <cstdint>
namespace hr::store
{
    class CalibrationStore
    {

    private:
        CalibrationStore();

        static int32_t y_calibration_value;
        static int32_t z_calibration_value;

    public:
        static int32_t GetYCalibrationValue();
        static void SetYCalibrationValue(int32_t value);
        static int32_t GetZCalibrationValue();
        static void SetZCalibrationValue(int32_t value);
    };
}
