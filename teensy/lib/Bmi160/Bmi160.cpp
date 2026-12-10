#include "Bmi160.h"

namespace {
constexpr uint8_t kChipId = 0xD1;
constexpr uint8_t kChipIdReg = 0x00;
constexpr uint8_t kStatusReg = 0x03;
constexpr uint8_t kGyroDataReg = 0x0C;
constexpr uint8_t kAccelDataReg = 0x12;
constexpr uint8_t kAccelConfReg = 0x40;
constexpr uint8_t kAccelRangeReg = 0x41;
constexpr uint8_t kGyroConfReg = 0x42;
constexpr uint8_t kGyroRangeReg = 0x43;
constexpr uint8_t kCommandReg = 0x7E;
}

Bmi160::Bmi160(const char *name, TwoWire &bus, uint8_t sda_pin, uint8_t scl_pin)
    : name_(name), bus_(bus), sda_pin_(sda_pin), scl_pin_(scl_pin) {}

void Bmi160::begin() {
  bus_.setSDA(sda_pin_);
  bus_.setSCL(scl_pin_);
  bus_.begin();
  bus_.setClock(400000);
}

bool Bmi160::read_bytes(uint8_t reg, uint8_t *buffer, size_t length, uint8_t &error_status) {
  if (!address_) {
    error_status = 0x81;
    return false;
  }
  bus_.beginTransmission(address_);
  bus_.write(reg);
  error_status = bus_.endTransmission(false);
  if (error_status != 0) return false;
  const uint8_t received = bus_.requestFrom(address_, static_cast<uint8_t>(length));
  if (received != length || bus_.available() < static_cast<int>(length)) {
    error_status = static_cast<uint8_t>(0x80 | received);
    return false;
  }
  for (size_t index = 0; index < length; ++index) buffer[index] = bus_.read();
  return true;
}

bool Bmi160::read_register(uint8_t reg, uint8_t &value, uint8_t &error_status) {
  return read_bytes(reg, &value, 1, error_status);
}

bool Bmi160::write_register(uint8_t reg, uint8_t value, uint8_t &error_status) {
  if (!address_) {
    error_status = 0x81;
    return false;
  }
  bus_.beginTransmission(address_);
  bus_.write(reg);
  bus_.write(value);
  error_status = bus_.endTransmission();
  return error_status == 0;
}

int16_t Bmi160::little_endian_i16(const uint8_t *bytes) {
  return static_cast<int16_t>(static_cast<uint16_t>(bytes[0]) |
                              (static_cast<uint16_t>(bytes[1]) << 8));
}

bool Bmi160::detect() {
  address_ = 0;
  present_ = false;
  for (uint8_t candidate : {static_cast<uint8_t>(0x68), static_cast<uint8_t>(0x69)}) {
    bus_.beginTransmission(candidate);
    if (bus_.endTransmission() != 0) continue;
    address_ = candidate;
    uint8_t chip_id = 0;
    uint8_t error_status = 0;
    if (read_register(kChipIdReg, chip_id, error_status) && chip_id == kChipId) {
      present_ = true;
      return true;
    }
    address_ = 0;
  }
  return false;
}

bool Bmi160::configure() {
  if (!present_) return false;
  uint8_t error_status = 0;
  if (!write_register(kCommandReg, 0xB6, error_status)) return false;
  delay(20);
  if (!write_register(kCommandReg, 0x11, error_status)) return false;
  delay(50);
  if (!write_register(kCommandReg, 0x15, error_status)) return false;
  delay(80);
  // BMI160 ODR 100 Hz + normal bandwidth; ±2 g and ±250 dps ranges.
  return write_register(kAccelConfReg, 0x28, error_status) &&
         write_register(kAccelRangeReg, 0x03, error_status) &&
         write_register(kGyroConfReg, 0x28, error_status) &&
         write_register(kGyroRangeReg, 0x03, error_status);
}

void Bmi160::scan(Stream &output) {
  output.print("I2C_SCAN_BEGIN,"); output.print(name_);
  output.print(",sda="); output.print(sda_pin_);
  output.print(",scl="); output.println(scl_pin_);
  // Probe only the two BMI160 address straps. A full 1..126 scan on an
  // unconnected Wire1 bus can spend several seconds timing out and would make
  // an optional base IMU delay normal startup.
  for (uint8_t candidate : {static_cast<uint8_t>(0x68), static_cast<uint8_t>(0x69)}) {
    bus_.beginTransmission(candidate);
    if (bus_.endTransmission() == 0) {
      output.print("I2C,"); output.print(name_); output.print(",0x"); output.println(candidate, HEX);
    }
  }
  output.print("I2C_SCAN_END,"); output.println(name_);
  const bool found = detect();
  if (!found) {
    output.print("IMU_UNSUPPORTED,"); output.print(name_);
    output.println(",expected=BMI160,chip_id=0xD1");
    return;
  }
  uint8_t chip_id = 0;
  uint8_t error_status = 0;
  read_register(kChipIdReg, chip_id, error_status);
  output.print("IMU_PROBE,"); output.print(name_);
  output.print(",addr=0x"); output.print(address_, HEX);
  output.print(",chip_id=0x"); output.print(chip_id, HEX);
  output.print(",i2c="); output.println(error_status);
}

bool Bmi160::read(Bmi160Sample &sample, uint8_t &error_status) {
  if (!present_) {
    error_status = 0x81;
    return false;
  }
  uint8_t gyro[6] = {};
  uint8_t accel[6] = {};
  if (!read_bytes(kGyroDataReg, gyro, sizeof(gyro), error_status) ||
      !read_bytes(kAccelDataReg, accel, sizeof(accel), error_status)) {
    return false;
  }
  sample.gyro_x = little_endian_i16(gyro);
  sample.gyro_y = little_endian_i16(gyro + 2);
  sample.gyro_z = little_endian_i16(gyro + 4);
  sample.accel_x = little_endian_i16(accel);
  sample.accel_y = little_endian_i16(accel + 2);
  sample.accel_z = little_endian_i16(accel + 4);
  return true;
}

bool Bmi160::diagnostics(uint8_t &chip_id, uint8_t &status_register) {
  uint8_t chip_status = 0;
  uint8_t status_status = 0;
  const bool chip_ok = present_ && read_register(kChipIdReg, chip_id, chip_status);
  const bool status_ok = present_ && read_register(kStatusReg, status_register, status_status);
  return chip_ok && status_ok;
}
