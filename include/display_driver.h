#pragma once
#ifndef LGFX_USE_V1
#define LGFX_USE_V1
#endif
#include <LovyanGFX.hpp>
#include <Wire.h>
#include "config.h"

// =============================================================================
// Calibrated LovyanGFX Driver for Seeed 1.47" JD9853A IPS (50 MHz SPI DMA)
// =============================================================================
class LGFX_XIAO_147 : public lgfx::LGFX_Device {
  lgfx::Panel_ST7789  _panel_instance;
  lgfx::Bus_SPI       _bus_instance;
  lgfx::Light_PWM     _light_instance;

public:
  LGFX_XIAO_147() {
    {
      auto cfg = _bus_instance.config();
      cfg.spi_host    = SPI2_HOST;
      cfg.spi_mode    = 0;
      cfg.freq_write  = 50000000;
      cfg.freq_read   = 16000000;
      cfg.spi_3wire   = false;
      cfg.use_lock    = true;
      cfg.dma_channel = SPI_DMA_CH_AUTO;

      cfg.pin_sclk = 7;  // D8
      cfg.pin_mosi = 9;  // D10
      cfg.pin_miso = 8;  // D9
      cfg.pin_dc   = 4;  // D3

      _bus_instance.config(cfg);
      _panel_instance.setBus(&_bus_instance);
    }

    {
      auto cfg = _panel_instance.config();
      cfg.pin_cs           = 3;     // D2
      cfg.pin_rst          = 13;    // RST
      cfg.pin_busy         = -1;
      cfg.panel_width      = 172;
      cfg.panel_height     = 320;
      cfg.offset_x         = 34;
      cfg.offset_y         = 0;
      cfg.offset_rotation  = 4;
      cfg.invert           = false;
      cfg.rgb_order        = false; // BGR
      cfg.readable         = false;
      cfg.dlen_16bit       = false;
      cfg.bus_shared       = true;

      _panel_instance.config(cfg);
    }

    {
      auto cfg = _light_instance.config();
      cfg.pin_bl      = 12;
      cfg.invert      = false;
      cfg.freq        = 44100;
      cfg.pwm_channel = 7;

      _light_instance.config(cfg);
      _panel_instance.setLight(&_light_instance);
    }

    setPanel(&_panel_instance);
  }
};

// =============================================================================
// Non-Blocking AXS5106L I2C Capacitive Touch Driver (fallback steering + tap)
// =============================================================================
class SafeTouch_AXS5106L {
  static constexpr uint8_t I2C_ADDR   = 0x63;
  static constexpr uint8_t DATA_REG   = 0x01;
  static constexpr uint8_t REPORT_LEN = 14;

  bool     _lastPressed  = false;
  uint32_t _lastPollMs   = 0;
  bool     _touchPresent = false;
  uint16_t _lastX        = 160;
  uint16_t _lastY        = 86;

public:
  bool begin() {
    pinMode(TOUCH_INT_PIN, INPUT_PULLUP);
    Wire.beginTransmission(I2C_ADDR);
    _touchPresent = (Wire.endTransmission() == 0);
    Serial.printf("[TOUCH] AXS5106L @0x%02X present=%d\n", I2C_ADDR, _touchPresent);
    return _touchPresent;
  }

  bool isPresent() const { return _touchPresent; }

  bool getTouch(uint16_t* outX, uint16_t* outY) {
    uint32_t now = millis();
    if (!_touchPresent) {
      if (now - _lastPollMs < 1000) return false;
      _lastPollMs = now;
      Wire.beginTransmission(I2C_ADDR);
      _touchPresent = (Wire.endTransmission() == 0);
      if (!_touchPresent) return false;
    }

    if (now - _lastPollMs < 20) {
      if (_lastPressed && outX && outY) { *outX = _lastX; *outY = _lastY; }
      return _lastPressed;
    }
    _lastPollMs = now;

    Wire.beginTransmission(I2C_ADDR);
    Wire.write(DATA_REG);
    if (Wire.endTransmission(true) != 0) {
      _lastPressed = false;
      return false;
    }

    if (Wire.requestFrom(I2C_ADDR, REPORT_LEN) < REPORT_LEN) {
      _lastPressed = false;
      return false;
    }

    uint8_t buf[REPORT_LEN];
    for (int i = 0; i < REPORT_LEN; i++) buf[i] = Wire.read();

    uint8_t numPoints = buf[1] & 0x0F;
    if (numPoints == 0) {
      _lastPressed = false;
      return false;
    }

    // Raw coordinates from AXS5106L portrait -> 90 deg landscape (320x172)
    uint16_t rawX = ((buf[2] & 0x0F) << 8) | buf[3];
    uint16_t rawY = ((buf[4] & 0x0F) << 8) | buf[5];

    // Calibrated exact landscape mapping for Seeed 1.47" AXS5106L (verified via Touch Debugger)
    int16_t lx = constrain((int16_t)rawY, 0, SCREEN_W - 1);
    int16_t ly = constrain((int16_t)rawX, 0, SCREEN_H - 1);

    _lastX = (uint16_t)lx;
    _lastY = (uint16_t)ly;
    _lastPressed = true;
    if (outX) *outX = _lastX;
    if (outY) *outY = _lastY;
    return true;
  }
};
