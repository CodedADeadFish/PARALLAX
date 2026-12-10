#include <Arduino.h>
#include <SPI.h>

#include <Bno085.h>

// Defaults are deliberately documented placeholders. Verify the breakout's
// CS/INT/RESET wiring before connecting it; the servo remains unpowered.
constexpr int8_t kBnoCs = 10;
constexpr int8_t kBnoInt = 2;
constexpr int8_t kBnoReset = 6;

Bno085 bno("carriage", kBnoCs, kBnoInt, kBnoReset, SPI);
uint32_t next_sample_us = 0;
uint32_t last_retry_ms = 0;

void emit_rpy(const Bno085Sample &sample) {
  const float sinr_cosp = 2.0f * (sample.qw * sample.qx + sample.qy * sample.qz);
  const float cosr_cosp = 1.0f - 2.0f * (sample.qx * sample.qx + sample.qy * sample.qy);
  const float roll = atan2f(sinr_cosp, cosr_cosp) * 180.0f / PI;
  const float sinp = 2.0f * (sample.qw * sample.qy - sample.qz * sample.qx);
  const float pitch = asinf(constrain(sinp, -1.0f, 1.0f)) * 180.0f / PI;
  const float siny_cosp = 2.0f * (sample.qw * sample.qz + sample.qx * sample.qy);
  const float cosy_cosp = 1.0f - 2.0f * (sample.qy * sample.qy + sample.qz * sample.qz);
  const float yaw = atan2f(siny_cosp, cosy_cosp) * 180.0f / PI;
  Serial.print("BNO085_RPY,"); Serial.print(bno.name()); Serial.print(',');
  Serial.print(sample.timestamp_us); Serial.print(',');
  Serial.print(roll, 3); Serial.print(','); Serial.print(pitch, 3); Serial.print(',');
  Serial.print(yaw, 3); Serial.print(','); Serial.println(sample.accuracy);
}

void emit_unavailable() {
  Serial.println("BNO085_UNAVAILABLE,carriage,check_spi_cs_int_reset_power");
}

void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 2000) {}
  SPI.begin();
  const bool ok = bno.begin();
  Serial.print("BNO085_START,interface=SPI,cs="); Serial.print(kBnoCs);
  Serial.print(",int="); Serial.print(kBnoInt);
  Serial.print(",reset="); Serial.print(kBnoReset);
  Serial.print(",present="); Serial.println(ok ? 1 : 0);
  if (!ok) emit_unavailable();
  next_sample_us = micros();
}

void loop() {
  const uint32_t now = micros();
  if (static_cast<int32_t>(now - next_sample_us) >= 0) {
    next_sample_us = now + 10000;  // 100 Hz initial report cadence
    Bno085Sample sample{};
    if (bno.read(sample)) {
      Serial.print("BNO085,"); Serial.print(bno.name()); Serial.print(',');
      Serial.print(sample.timestamp_us); Serial.print(','); Serial.print(sample.sequence);
      Serial.print(','); Serial.print(sample.qx, 7); Serial.print(','); Serial.print(sample.qy, 7);
      Serial.print(','); Serial.print(sample.qz, 7); Serial.print(','); Serial.print(sample.qw, 7);
      Serial.print(','); Serial.print(sample.ax, 5); Serial.print(','); Serial.print(sample.ay, 5);
      Serial.print(','); Serial.print(sample.az, 5); Serial.print(','); Serial.print(sample.gx, 5);
      Serial.print(','); Serial.print(sample.gy, 5); Serial.print(','); Serial.print(sample.gz, 5);
      Serial.print(','); Serial.print(sample.gravity_x, 5); Serial.print(','); Serial.print(sample.gravity_y, 5);
      Serial.print(','); Serial.print(sample.gravity_z, 5); Serial.print(','); Serial.print(sample.accuracy);
      Serial.print(','); Serial.println(sample.calibration);
      emit_rpy(sample);
    }
  }
  if (!bno.present() && millis() - last_retry_ms > 3000) {
    last_retry_ms = millis();
    if (bno.begin()) Serial.println("BNO085_RECOVERED,carriage");
  }
}
