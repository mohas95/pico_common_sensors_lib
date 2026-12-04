#pragma once
// pico_common_sensors_lib — include this one header to get everything.

#define PICO_COMMON_SENSORS_VERSION_MAJOR 0
#define PICO_COMMON_SENSORS_VERSION_MINOR 2
#define PICO_COMMON_SENSORS_VERSION_PATCH 0
#define PICO_COMMON_SENSORS_VERSION_STRING "0.2.0"

#include "Sensor.h"
#include "SensorUtils.h"

// Analog
#include "AnalogSensor.h"
#include "DFRobot_PH_Analog.h"
#include "DFRobot_EC_Analog.h"
#include "DFRobot_CalibrationManager.h"

// I2C
#include "SHT35_i2c.h"
#include "k30_i2c.h"
#include "o2ezo_i2c.h"

// 1-Wire
#include "DS18B20_onewire.h"

// UART
#include "DFRobot_A02YYUW_Uart.h"

// Control
#include "bangbangController.h"
