# PARALLAX last working Teensy firmware

This folder is an Arduino IDE uploadable copy of the last committed servo +
dual-BMI160 firmware (`dc82b5c`, **Add optional dual BMI160 acquisition**).
It deliberately does not include the newer optional BNO085 code.

## Upload from Arduino IDE

1. Copy `ParallaxLastWorking.ino` to your computer and open it in Arduino IDE.
   The BMI160 driver is embedded in this `.ino`, so it does not require a
   separate BMI160 library or the companion files. `Bmi160.h` and `Bmi160.cpp`
   remain in this folder as reference copies.
2. Select **Teensy 4.1** and the Teensy USB serial/communication option.
3. Select the Teensy’s current USB port.
4. Upload. If the IDE asks for the button, press the Teensy program button once.
5. Reconnect the Teensy to the Pi only after the upload completes.

The firmware boots with the servo output disabled. It expects the existing
wiring: servo PWM on pin 9, carriage BMI160 on `Wire` SDA 18/SCL 19, and base
BMI160 on `Wire1` SDA 17/SCL 16. It accepts `SWEEP ON`, `SWEEP OFF`, `CENTER`,
`PULSE <microseconds>`, `SWEEP ANGLE 1-90`, `SWEEP SPEED PRECISION|FINE|SLOW|NORMAL|FAST`,
`IMU RATE 100|200`, `STATUS`, `DIAG`, and `I2C_SCAN` over USB serial at 115200.

Keep the external servo supply disconnected for the first serial/IMU check.
This copy is for manual recovery; the canonical source remains
`teensy/src/main.cpp` and the commit noted above.
