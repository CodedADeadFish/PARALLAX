#include "Bno085.h"

Bno085::Bno085(const char *name, int8_t cs_pin, int8_t int_pin, int8_t reset_pin,
               SPIClass &bus)
    : name_(name), cs_pin_(cs_pin), int_pin_(int_pin), reset_pin_(reset_pin), bus_(bus)
#if PARALLAX_HAS_BNO085
      , sensor_(reset_pin)
#endif
{
}

bool Bno085::begin() {
#if PARALLAX_HAS_BNO085
  if (!sensor_.begin_SPI(cs_pin_, int_pin_, &bus_)) {
    present_ = false;
    return false;
  }
  // Game rotation vector avoids magnetic-field dependence near the servo.
  sensor_.enableReport(SH2_GAME_ROTATION_VECTOR, 10000);
  sensor_.enableReport(SH2_LINEAR_ACCELERATION, 10000);
  sensor_.enableReport(SH2_GYROSCOPE_CALIBRATED, 10000);
  sensor_.enableReport(SH2_GRAVITY, 10000);
  present_ = true;
  return true;
#else
  present_ = false;
  return false;
#endif
}

bool Bno085::read(Bno085Sample &sample) {
#if PARALLAX_HAS_BNO085
  if (!present_) return false;
  sh2_SensorValue_t value{};
  bool received = false;
  while (sensor_.getSensorEvent(&value)) {
    received = true;
    switch (value.sensorId) {
      case SH2_GAME_ROTATION_VECTOR:
        sample.qx = value.un.gameRotationVector.i;
        sample.qy = value.un.gameRotationVector.j;
        sample.qz = value.un.gameRotationVector.k;
        sample.qw = value.un.gameRotationVector.real;
        sample.accuracy = value.status;
        break;
      case SH2_LINEAR_ACCELERATION:
        sample.ax = value.un.linearAcceleration.x;
        sample.ay = value.un.linearAcceleration.y;
        sample.az = value.un.linearAcceleration.z;
        sample.calibration = value.status;
        break;
      case SH2_GYROSCOPE_CALIBRATED:
        sample.gx = value.un.gyroscope.x;
        sample.gy = value.un.gyroscope.y;
        sample.gz = value.un.gyroscope.z;
        break;
      case SH2_GRAVITY:
        sample.gravity_x = value.un.gravity.x;
        sample.gravity_y = value.un.gravity.y;
        sample.gravity_z = value.un.gravity.z;
        break;
      default:
        break;
    }
  }
  if (!received) return false;
  sample.timestamp_us = micros();
  sample.sequence = sequence_++;
  return true;
#else
  (void)sample;
  return false;
#endif
}
