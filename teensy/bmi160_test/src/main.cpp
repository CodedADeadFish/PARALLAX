#include <Arduino.h>
#include <Wire.h>

#include <Bmi160.h>

namespace {
constexpr uint32_t kSamplePeriodUs = 10000;  // 100 Hz
Bmi160 carriage_imu("carriage", Wire, 18, 19);
Bmi160 base_imu("base", Wire1, 17, 16);
uint32_t next_sample_us = 0;
String command;

void emit_diag(const char *label, Bmi160 &imu) {
  uint8_t chip_id = 0;
  uint8_t status_register = 0;
  const bool valid = imu.diagnostics(chip_id, status_register);
  Serial.print("BMI160_DIAG,"); Serial.print(label);
  Serial.print(",addr=0x"); Serial.print(imu.address(), HEX);
  Serial.print(",valid="); Serial.print(valid ? 1 : 0);
  Serial.print(",chip_id=0x"); Serial.print(chip_id, HEX);
  Serial.print(",status=0x"); Serial.println(status_register, HEX);
}

void emit_sample(const char *label, Bmi160 &imu, uint32_t timestamp_us) {
  Bmi160Sample sample{};
  uint8_t error_status = 0;
  if (!imu.present()) {
    Serial.print("IMU,"); Serial.print(label); Serial.print(',');
    Serial.print(timestamp_us); Serial.println(",NA,NA,NA,NA,NA,NA");
    return;
  }
  if (!imu.read(sample, error_status)) {
    Serial.print("BMI160_I2C_ERROR,"); Serial.print(label); Serial.print(',');
    Serial.print(timestamp_us); Serial.print(",i2c="); Serial.println(error_status);
    return;
  }
  Serial.print("IMU,"); Serial.print(label); Serial.print(','); Serial.print(timestamp_us);
  Serial.print(','); Serial.print(sample.accel_x); Serial.print(','); Serial.print(sample.accel_y);
  Serial.print(','); Serial.print(sample.accel_z); Serial.print(','); Serial.print(sample.gyro_x);
  Serial.print(','); Serial.print(sample.gyro_y); Serial.print(','); Serial.println(sample.gyro_z);
}

void handle_command(String value) {
  value.trim();
  value.toUpperCase();
  if (value == "DIAG") {
    emit_diag("carriage", carriage_imu);
    emit_diag("base", base_imu);
  } else if (value == "I2C_SCAN") {
    carriage_imu.scan(Serial);
    base_imu.scan(Serial);
    carriage_imu.configure();
    base_imu.configure();
  } else if (value == "RESET") {
    carriage_imu.configure();
    base_imu.configure();
    Serial.println("BMI160_RECONFIGURED");
  } else {
    Serial.println("BMI160_COMMANDS,DIAG|I2C_SCAN|RESET");
  }
}
}

void setup() {
  Serial.begin(115200);
  carriage_imu.begin();
  base_imu.begin();
  Serial.println("BMI160_TEST_START,carriage=SDA18/SCL19,base=SDA17/SCL16,rate_hz=100");
  carriage_imu.scan(Serial);
  base_imu.scan(Serial);
  carriage_imu.configure();
  base_imu.configure();
  Serial.println("BMI160_TEST_READY,servo_output=disabled");
  next_sample_us = micros();
}

void loop() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (command.length()) { handle_command(command); command = ""; }
    } else if (command.length() < 32) {
      command += c;
    }
  }
  const uint32_t now = micros();
  if (static_cast<int32_t>(now - next_sample_us) >= 0) {
    next_sample_us += kSamplePeriodUs;
    const uint32_t timestamp_us = micros();
    emit_sample("carriage", carriage_imu, timestamp_us);
    emit_sample("base", base_imu, timestamp_us);
  }
}
