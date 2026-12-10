#pragma once

#include <Arduino.h>
#include <Wire.h>

struct Bmi160Sample {
  int16_t accel_x;
  int16_t accel_y;
  int16_t accel_z;
  int16_t gyro_x;
  int16_t gyro_y;
  int16_t gyro_z;
};

class Bmi160 {
 public:
  Bmi160(const char *name, TwoWire &bus, uint8_t sda_pin, uint8_t scl_pin);

  void begin();
  void scan(Stream &output);
  bool detect();
  bool configure();
  bool read(Bmi160Sample &sample, uint8_t &error_status);
  bool diagnostics(uint8_t &chip_id, uint8_t &status_register);

  const char *name() const { return name_; }
  uint8_t address() const { return address_; }
  bool present() const { return present_; }
  uint8_t sda_pin() const { return sda_pin_; }
  uint8_t scl_pin() const { return scl_pin_; }

 private:
  bool read_bytes(uint8_t reg, uint8_t *buffer, size_t length, uint8_t &error_status);
  bool read_register(uint8_t reg, uint8_t &value, uint8_t &error_status);
  bool write_register(uint8_t reg, uint8_t value, uint8_t &error_status);
  static int16_t little_endian_i16(const uint8_t *bytes);

  const char *name_;
  TwoWire &bus_;
  uint8_t sda_pin_;
  uint8_t scl_pin_;
  uint8_t address_ = 0;
  bool present_ = false;
};
