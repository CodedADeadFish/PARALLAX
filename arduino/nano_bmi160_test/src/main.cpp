#include <Arduino.h>
#include <Wire.h>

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
constexpr uint32_t kSamplePeriodMs = 10;

uint8_t imu_address = 0;
uint32_t next_sample_ms = 0;
String command;

bool read_bytes(uint8_t address, uint8_t reg, uint8_t *buffer, uint8_t length) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address, length) != length) return false;
  for (uint8_t i = 0; i < length; ++i) buffer[i] = Wire.read();
  return true;
}

bool write_reg(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imu_address);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

int16_t le_i16(const uint8_t *bytes) {
  return static_cast<int16_t>(static_cast<uint16_t>(bytes[0]) |
                              (static_cast<uint16_t>(bytes[1]) << 8));
}

bool read_reg(uint8_t address, uint8_t reg, uint8_t &value) {
  return read_bytes(address, reg, &value, 1);
}

void detect() {
  imu_address = 0;
  const uint8_t addresses[] = {0x68, 0x69};
  for (uint8_t index = 0; index < 2; ++index) {
    const uint8_t address = addresses[index];
    uint8_t chip_id = 0;
    if (read_reg(address, kChipIdReg, chip_id)) {
      Serial.print("BMI160_PROBE,addr=0x"); Serial.print(address, HEX);
      Serial.print(",chip_id=0x"); Serial.println(chip_id, HEX);
      if (chip_id == kChipId && imu_address == 0) imu_address = address;
    }
  }
  if (!imu_address) {
    Serial.println("BMI160_NOT_FOUND,expected_chip_id=0xD1,address=0x68_or_0x69");
    return;
  }
  write_reg(kCommandReg, 0xB6); delay(20);
  write_reg(kCommandReg, 0x11); delay(50);
  write_reg(kCommandReg, 0x15); delay(80);
  write_reg(kAccelConfReg, 0x28);
  write_reg(kAccelRangeReg, 0x03);
  write_reg(kGyroConfReg, 0x28);
  write_reg(kGyroRangeReg, 0x03);
  Serial.print("BMI160_READY,addr=0x"); Serial.println(imu_address, HEX);
}

void diag() {
  uint8_t chip_id = 0, status = 0;
  const bool chip_ok = imu_address && read_reg(imu_address, kChipIdReg, chip_id);
  const bool status_ok = imu_address && read_reg(imu_address, kStatusReg, status);
  Serial.print("BMI160_DIAG,addr=0x"); Serial.print(imu_address, HEX);
  Serial.print(",valid="); Serial.print(chip_ok && status_ok && chip_id == kChipId ? 1 : 0);
  Serial.print(",chip_id=0x"); Serial.print(chip_id, HEX);
  Serial.print(",status=0x"); Serial.println(status, HEX);
}

void sample() {
  if (!imu_address) return;
  uint8_t gyro[6] = {}, accel[6] = {};
  if (!read_bytes(imu_address, kGyroDataReg, gyro, sizeof(gyro)) ||
      !read_bytes(imu_address, kAccelDataReg, accel, sizeof(accel))) {
    Serial.print("BMI160_I2C_ERROR,"); Serial.println(millis());
    return;
  }
  Serial.print("IMU,nano,"); Serial.print(millis());
  Serial.print(','); Serial.print(le_i16(accel));
  Serial.print(','); Serial.print(le_i16(accel + 2));
  Serial.print(','); Serial.print(le_i16(accel + 4));
  Serial.print(','); Serial.print(le_i16(gyro));
  Serial.print(','); Serial.print(le_i16(gyro + 2));
  Serial.print(','); Serial.println(le_i16(gyro + 4));
}

void handle_command(String value) {
  value.trim(); value.toUpperCase();
  if (value == "DIAG") diag();
  else if (value == "SCAN") detect();
  else Serial.println("BMI160_COMMANDS,DIAG|SCAN");
}
}

void setup() {
  Serial.begin(115200);
  Wire.begin(); // Nano A4=SDA, A5=SCL
  Wire.setClock(100000);
  Serial.println("BMI160_NANO_TEST_START,SDA=A4,SCL=A5,rate_hz=100,servo=none");
  detect();
  next_sample_ms = millis();
}

void loop() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (command.length()) { handle_command(command); command = ""; }
    } else if (command.length() < 24) command += c;
  }
  const uint32_t now = millis();
  if (imu_address && static_cast<int32_t>(now - next_sample_ms) >= 0) {
    next_sample_ms += kSamplePeriodMs;
    sample();
  }
}
