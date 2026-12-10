#include <Arduino.h>
#include <Servo.h>
#include <SPI.h>
#include <Wire.h>

#include <Bno085.h>
#include <Bmi160.h>

namespace {
constexpr uint8_t kServoPin = 9;
constexpr int kMinPulseUs = 500;
constexpr int kCenterPulseUs = 1500;
constexpr int kMaxPulseUs = 2500;
constexpr uint32_t kDefaultImuPeriodUs = 10000;  // 100 Hz
constexpr uint32_t kSlowSweepIntervalUs = 100000;
constexpr uint32_t kFineSweepIntervalUs = 120000;
constexpr uint32_t kPrecisionSweepIntervalUs = 160000;
constexpr uint32_t kNormalSweepIntervalUs = 50000;
constexpr uint32_t kFastSweepIntervalUs = 25000;
constexpr uint32_t kCenterStepIntervalUs = 20000;
constexpr int kMaxSweepAngleDeg = 90;
constexpr int kDefaultSweepAngleDeg = 30;

Servo servo;
Bmi160 carriage_imu("carriage", Wire, 18, 19);
Bmi160 base_imu("base", Wire1, 17, 16);
// Optional BNO085 carriage orientation. Verify these placeholder pins before
// enabling the BNO085 PlatformIO profile.
Bno085 carriage_bno085("carriage_bno085", 10, 2, 6, SPI);
bool servo_enabled = false;
bool sweeping = false;
bool centering = false;
int pulse_us = kCenterPulseUs;
int sweep_direction = 1;
const char *sweep_speed = "NORMAL";
int sweep_step_us = 10;
uint32_t sweep_interval_us = kNormalSweepIntervalUs;
int sweep_angle_deg = kDefaultSweepAngleDeg;
int sweep_min_pulse_us = kCenterPulseUs - (kDefaultSweepAngleDeg * (kMaxPulseUs - kCenterPulseUs) / kMaxSweepAngleDeg);
int sweep_max_pulse_us = kCenterPulseUs + (kDefaultSweepAngleDeg * (kMaxPulseUs - kCenterPulseUs) / kMaxSweepAngleDeg);
uint32_t imu_period_us = kDefaultImuPeriodUs;
uint32_t next_imu_us = 0;
uint32_t last_status_ms = 0;
uint32_t last_imu_retry_ms = 0;
bool bno085_unavailable_reported = false;
String command;

void emit_diag(const char *label, Bmi160 &imu) {
  uint8_t chip_id = 0;
  uint8_t status_register = 0;
  const bool valid = imu.diagnostics(chip_id, status_register);
  Serial.print("IMU_DIAG,"); Serial.print(label);
  Serial.print(",addr=0x"); Serial.print(imu.address(), HEX);
  Serial.print(",valid="); Serial.print(valid ? 1 : 0);
  Serial.print(",chip_id=0x"); Serial.print(chip_id, HEX);
  Serial.print(",status=0x"); Serial.println(status_register, HEX);
}

void emit_all_diag() {
  emit_diag("carriage", carriage_imu);
  emit_diag("base", base_imu);
}

void emit_format() {
  Serial.print("IMU_FORMAT,BMI160,instances=carriage|base,accel_lsb_per_g=16384");
  Serial.print(",gyro_lsb_per_dps=131.2,rate_hz=");
  Serial.println(1000000UL / imu_period_us);
}

void scan_imus() {
  carriage_imu.scan(Serial);
  base_imu.scan(Serial);
  carriage_imu.configure();
  base_imu.configure();
  emit_format();
}

void retry_imus_if_missing() {
  const uint32_t now = millis();
  if (now - last_imu_retry_ms < 3000) return;
  last_imu_retry_ms = now;
  for (Bmi160 *imu : {&carriage_imu, &base_imu}) {
    if (imu->present()) continue;
    if (imu->detect() && imu->configure()) {
      Serial.print("IMU_RECOVERED,"); Serial.print(imu->name());
      Serial.print(",addr=0x"); Serial.println(imu->address(), HEX);
    }
  }
  if (!carriage_bno085.present() && carriage_bno085.begin()) {
    Serial.println("BNO085_RECOVERED,carriage_bno085");
    bno085_unavailable_reported = false;
  } else if (!carriage_bno085.present() && !bno085_unavailable_reported) {
    Serial.println("BNO085_UNAVAILABLE,carriage_bno085,optional_spi_profile");
    bno085_unavailable_reported = true;
  }
}

void emit_imu(const char *label, Bmi160 &imu, uint32_t timestamp_us) {
  Bmi160Sample sample{};
  uint8_t error_status = 0;
  if (!imu.present()) {
    Serial.print("IMU,"); Serial.print(label); Serial.print(',');
    Serial.print(timestamp_us); Serial.println(",NA,NA,NA,NA,NA,NA");
    return;
  }
  if (!imu.read(sample, error_status)) {
    Serial.print("IMU_ERR,"); Serial.print(label); Serial.print(',');
    Serial.print(timestamp_us); Serial.print(",i2c="); Serial.println(error_status);
    return;
  }
  Serial.print("IMU,"); Serial.print(label); Serial.print(','); Serial.print(timestamp_us);
  Serial.print(','); Serial.print(sample.accel_x); Serial.print(','); Serial.print(sample.accel_y);
  Serial.print(','); Serial.print(sample.accel_z); Serial.print(','); Serial.print(sample.gyro_x);
  Serial.print(','); Serial.print(sample.gyro_y); Serial.print(','); Serial.println(sample.gyro_z);
}

void emit_imus() {
  const uint32_t timestamp_us = micros();
  emit_imu("carriage", carriage_imu, timestamp_us);
  emit_imu("base", base_imu, timestamp_us);
  Bno085Sample sample{};
  if (!carriage_bno085.present() || !carriage_bno085.read(sample)) return;
  Serial.print("BNO085,"); Serial.print(carriage_bno085.name()); Serial.print(',');
  Serial.print(sample.timestamp_us); Serial.print(','); Serial.print(sample.sequence);
  Serial.print(','); Serial.print(sample.qx, 7); Serial.print(','); Serial.print(sample.qy, 7);
  Serial.print(','); Serial.print(sample.qz, 7); Serial.print(','); Serial.print(sample.qw, 7);
  Serial.print(','); Serial.print(sample.ax, 5); Serial.print(','); Serial.print(sample.ay, 5);
  Serial.print(','); Serial.print(sample.az, 5); Serial.print(','); Serial.print(sample.gx, 5);
  Serial.print(','); Serial.print(sample.gy, 5); Serial.print(','); Serial.print(sample.gz, 5);
  Serial.print(','); Serial.print(sample.gravity_x, 5); Serial.print(','); Serial.print(sample.gravity_y, 5);
  Serial.print(','); Serial.print(sample.gravity_z, 5); Serial.print(','); Serial.print(sample.accuracy);
  Serial.print(','); Serial.println(sample.calibration);
}

void emit_servo() {
  Serial.print("SERVO,");
  Serial.print(micros());
  Serial.print(','); Serial.print(pulse_us);
  Serial.print(','); Serial.println(servo_enabled ? (sweeping ? "SWEEP" : "HOLD") : "DISABLED");
}

void set_pulse(int requested) {
  pulse_us = constrain(requested, kMinPulseUs, kMaxPulseUs);
  if (servo_enabled) servo.writeMicroseconds(pulse_us);
  emit_servo();
}

void set_sweep_speed(String value) {
  value.trim();
  value.toUpperCase();
  if (value == "PRECISION") {
    sweep_speed = "PRECISION";
    sweep_step_us = 1;
    sweep_interval_us = kPrecisionSweepIntervalUs;
  } else if (value == "FINE") {
    sweep_speed = "FINE";
    sweep_step_us = 2;
    sweep_interval_us = kFineSweepIntervalUs;
  } else if (value == "SLOW") {
    sweep_speed = "SLOW";
    sweep_step_us = 5;
    sweep_interval_us = kSlowSweepIntervalUs;
  } else if (value == "FAST") {
    sweep_speed = "FAST";
    sweep_step_us = 10;
    sweep_interval_us = kFastSweepIntervalUs;
  } else if (value == "NORMAL") {
    sweep_speed = "NORMAL";
    sweep_step_us = 10;
    sweep_interval_us = kNormalSweepIntervalUs;
  } else {
    Serial.println("SERVO_SPEED_ERROR,expected=PRECISION|FINE|SLOW|NORMAL|FAST");
    return;
  }
  Serial.print("SERVO_SPEED,"); Serial.print(sweep_speed);
  Serial.print(",step_us="); Serial.print(sweep_step_us);
  Serial.print(",interval_us="); Serial.println(sweep_interval_us);
}

void set_sweep_angle(String value) {
  value.trim();
  int requested = value.toInt();
  if (requested < 1 || requested > kMaxSweepAngleDeg) {
    Serial.print("SERVO_ANGLE_ERROR,expected=1-"); Serial.println(kMaxSweepAngleDeg);
    return;
  }
  sweep_angle_deg = requested;
  const int pulse_delta = requested * (kMaxPulseUs - kCenterPulseUs) / kMaxSweepAngleDeg;
  sweep_min_pulse_us = kCenterPulseUs - pulse_delta;
  sweep_max_pulse_us = kCenterPulseUs + pulse_delta;
  if (pulse_us < sweep_min_pulse_us) pulse_us = sweep_min_pulse_us;
  if (pulse_us > sweep_max_pulse_us) pulse_us = sweep_max_pulse_us;
  if (servo_enabled) servo.writeMicroseconds(pulse_us);
  Serial.print("SERVO_ANGLE,half_deg="); Serial.print(sweep_angle_deg);
  Serial.print(",min_pulse_us="); Serial.print(sweep_min_pulse_us);
  Serial.print(",max_pulse_us="); Serial.println(sweep_max_pulse_us);
}

void set_imu_rate(String value) {
  value.trim();
  const int requested = value.toInt();
  if (requested != 100 && requested != 200) {
    Serial.println("IMU_RATE_ERROR,expected=100|200");
    return;
  }
  imu_period_us = 1000000UL / static_cast<uint32_t>(requested);
  next_imu_us = micros() + imu_period_us;
  Serial.print("IMU_RATE,"); Serial.println(requested);
  emit_format();
}

void handle_command(String value) {
  value.trim();
  value.toUpperCase();
  if (value == "SWEEP ON") {
    centering = false;
    servo_enabled = true;
    sweeping = true;
    servo.attach(kServoPin, kMinPulseUs, kMaxPulseUs);
    servo.writeMicroseconds(pulse_us);
    emit_servo();
  } else if (value == "SWEEP OFF" || value == "DISABLE") {
    sweeping = false;
    centering = false;
    servo_enabled = false;
    if (servo.attached()) servo.detach();
    Serial.println("SERVO_DISABLED");
  } else if (value == "CENTER") {
    sweeping = false;
    servo_enabled = true;
    if (!servo.attached()) servo.attach(kServoPin, kMinPulseUs, kMaxPulseUs);
    centering = true;
    Serial.println("SERVO_CENTERING");
  } else if (value.startsWith("PULSE ")) {
    sweeping = false;
    centering = false;
    set_pulse(value.substring(6).toInt());
  } else if (value == "STATUS") {
    Serial.print("STATUS,imu_carriage=0x"); Serial.print(carriage_imu.address(), HEX);
    Serial.print(",imu_base=0x"); Serial.print(base_imu.address(), HEX);
    Serial.print(",servo="); Serial.print(servo_enabled ? "enabled" : "disabled");
    Serial.print(",pulse="); Serial.print(pulse_us);
    Serial.print(",speed="); Serial.print(sweep_speed);
    Serial.print(",angle="); Serial.print(sweep_angle_deg);
    Serial.print(",imu_rate_hz="); Serial.println(1000000UL / imu_period_us);
  } else if (value.startsWith("SWEEP ANGLE ")) {
    set_sweep_angle(value.substring(12));
  } else if (value.startsWith("SWEEP SPEED ")) {
    set_sweep_speed(value.substring(12));
  } else if (value.startsWith("IMU RATE ")) {
    set_imu_rate(value.substring(9));
  } else if (value == "I2C_SCAN") {
    scan_imus();
  } else if (value == "DIAG") {
    emit_all_diag();
  }
}

void update_sweep() {
  static uint32_t last_step_us = 0;
  const uint32_t now = micros();
  if (!sweeping || centering || now - last_step_us < sweep_interval_us) return;
  last_step_us = now;
  pulse_us += sweep_direction * sweep_step_us;
  if (pulse_us >= sweep_max_pulse_us) { pulse_us = sweep_max_pulse_us; sweep_direction = -1; }
  if (pulse_us <= sweep_min_pulse_us) { pulse_us = sweep_min_pulse_us; sweep_direction = 1; }
  servo.writeMicroseconds(pulse_us);
  emit_servo();
}

void update_centering() {
  static uint32_t last_center_step_us = 0;
  const uint32_t now = micros();
  if (!centering || now - last_center_step_us < kCenterStepIntervalUs) return;
  last_center_step_us = now;
  if (pulse_us == kCenterPulseUs) {
    centering = false;
    Serial.println("SERVO_CENTERED");
    emit_servo();
    return;
  }
  const int step = pulse_us < kCenterPulseUs ? 5 : -5;
  pulse_us += step;
  if ((step > 0 && pulse_us > kCenterPulseUs) || (step < 0 && pulse_us < kCenterPulseUs)) pulse_us = kCenterPulseUs;
  servo.writeMicroseconds(pulse_us);
  emit_servo();
}
}

void setup() {
  Serial.begin(115200);
  carriage_imu.begin();
  base_imu.begin();
  SPI.begin();
  if (!carriage_bno085.begin()) {
    Serial.println("BNO085_UNAVAILABLE,carriage_bno085,optional_spi_profile");
    bno085_unavailable_reported = true;
  }
  scan_imus();
  Serial.println("READY,imu=carriage+base,servo=disabled,command=SWEEP ANGLE 1-90|SWEEP SPEED PRECISION|FINE|SLOW|NORMAL|FAST|SWEEP ON|SWEEP OFF|CENTER|PULSE n|IMU RATE 100|IMU RATE 200|STATUS|DIAG|I2C_SCAN");
  next_imu_us = micros();
}

void loop() {
  while (Serial.available()) {
    const char c = static_cast<char>(Serial.read());
    if (c == '\n' || c == '\r') {
      if (command.length()) { handle_command(command); command = ""; }
    } else if (command.length() < 80) {
      command += c;
    }
  }
  retry_imus_if_missing();
  const uint32_t now = micros();
  if (static_cast<int32_t>(now - next_imu_us) >= 0) {
    next_imu_us += imu_period_us;
    emit_imus();
  }
  update_centering();
  update_sweep();
  if (millis() - last_status_ms > 1000) {
    last_status_ms = millis();
    Serial.print("HEARTBEAT,"); Serial.println(micros());
  }
}
