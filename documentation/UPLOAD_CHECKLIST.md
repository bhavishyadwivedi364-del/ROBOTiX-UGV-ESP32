# Upload and first-run checklist

- [ ] Confirm the board is a classic ESP32 with Bluetooth Classic support.
- [ ] Install Arduino-ESP32 core 3.x.
- [ ] Set a private Wi-Fi SSID and password in the sketch.
- [ ] Verify every GPIO against the actual wiring.
- [ ] Level-shift HC-SR04 Echo to 3.3 V.
- [ ] Disconnect loads or raise wheels for first power-up.
- [ ] Upload and confirm the AP appears.
- [ ] Open `http://192.168.4.1` and check the status indicator.
- [ ] Test stop, then each direction at 30%.
- [ ] Test Bluetooth pairing and each single-character command.
- [ ] Test Smart Avoid with a soft obstacle and verify servo direction.
- [ ] Test line sensors over the actual track; adjust `SENSOR_THRESHOLD` and `BLACK_IS_HIGH` if required.
- [ ] Test power loss / controller disconnect behavior before normal operation.
