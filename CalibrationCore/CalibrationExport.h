#pragma once

#ifdef CALIBRATION_CORE_EXPORTS
#define CALIB_API __declspec(dllexport)
#else
#define CALIB_API __declspec(dllimport)
#endif