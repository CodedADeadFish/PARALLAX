#pragma once

#include <Arduino.h>
#include <SPI.h>

// The Adafruit library is included only by the BNO085 PlatformIO profile.
// The default PARALLAX firmware therefore still compiles when the sensor or
// its library is not present.
#if __has_include(<Adafruit_BNO08x.h>)
#include <Adafruit_BNO08x.h>
#define PARALLAX_HAS_BNO085 1
#else
#define PARALLAX_HAS_BNO085 0
#endif

struct Bno085Sample {
  uint32_t timestamp_us = 0;
  uint32_t sequence = 0;
  float qx = 0.0f, qy = 0.0f, qz = 0.0f, qw = 1.0f;
  float ax = 0.0f, ay = 0.0f, az = 0.0f;
  float gx = 0.0f, gy = 0.0f, gz = 0.0f;
  float gravity_x = 0.0f, gravity_y = 0.0f, gravity_z = 0.0f;
  int accuracy = -1;
  int calibration = -1;
};

class Bno085 {
 public:
  Bno085(const char *name, int8_t cs_pin, int8_t int_pin, int8_t reset_pin,
         SPIClass &bus = SPI);

  bool begin();
  bool read(Bno085Sample &sample);
  bool present() const { return present_; }
  const char *name() const { return name_; }

 private:
  const char *name_;
  int8_t cs_pin_;
  int8_t int_pin_;
  int8_t reset_pin_;
  SPIClass &bus_;
  bool present_ = false;
  uint32_t sequence_ = 0;
#if PARALLAX_HAS_BNO085
  Adafruit_BNO08x sensor_;
#endif
};
