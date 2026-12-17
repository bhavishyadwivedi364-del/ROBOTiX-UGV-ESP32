# Hardware and pin mapping — ESP32 version

| Function | ESP32 GPIO |
|---|---:|
| L298N ENA + ENB (shared PWM) | 14 |
| Left motor IN1 / IN2 | 27 / 26 |
| Right motor IN1 / IN2 | 25 / 33 |
| Scan servo signal | 13 |
| HC-SR04 Trigger | 18 |
| HC-SR04 Echo | 19 |
| Left IR analog output | 34 |
| Right IR digital output | 35 |

## Electrical cautions

- ESP32 GPIO is 3.3 V logic. **Level-shift the HC-SR04 Echo output** before connecting it to GPIO19.
- GPIO34 and GPIO35 are input-only pins on the classic ESP32.
- The motor driver and ESP32 must share a suitable ground reference.
- Power motors and the servo from an appropriate external supply; do not draw motor/servo current from the ESP32 3.3 V pin.
- Check the actual L298N board's enable wiring. This sketch assumes ENA and ENB are tied to GPIO14 and therefore share one PWM duty cycle.
- Confirm motor polarity and servo scan direction with the wheels lifted before autonomous operation.
