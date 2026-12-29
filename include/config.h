#pragma once
#include <Arduino.h>

static constexpr int8_t I2C_SDA_PIN    = 5;   // D4 (Touch + IMU SDA)
static constexpr int8_t I2C_SCL_PIN    = 6;   // D5 (Touch + IMU SCL)
static constexpr int8_t SD_CS_PIN      = 43;  // D6 (Hold HIGH to keep SPI clean)
static constexpr int8_t TOUCH_INT_PIN  = 44;  // D7 (AXS5106L INT)

static constexpr int8_t BTN_THR_UP_PIN = 11;  // D19: Throttle UP
static constexpr int8_t BTN_THR_DN_PIN = 42;  // D15: Throttle DOWN
static constexpr int8_t BTN_BOOT_PIN   = 0;   // BOOT: Select / Recenter / Toggle AUTO

static constexpr int8_t BAT_ADC_PIN    = 10;  // D16: Battery ADC
static constexpr float  DIVIDER_RATIO  = (316.0f + 160.0f) / 160.0f;

static constexpr int SCREEN_W = 320;
static constexpr int SCREEN_H = 172;
