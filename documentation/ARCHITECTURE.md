# System architecture

```text
Phone / Laptop
  ├─ Wi-Fi AP → HTTP dashboard → ESP32 WebServer
  │                              ├─ manual drive commands
  │                              ├─ mode / speed / status endpoints
  │                              └─ emergency stop
  └─ Bluetooth Classic serial → ESP32 BluetoothSerial

ESP32 controller
  ├─ L298N → left and right DC drive motors
  ├─ HC-SR04 → obstacle distance
  ├─ SG90 → left/right ultrasonic scan
  └─ IR analog + digital sensors → line following
```

The firmware has three modes: `remote`, `avoid`, and `line`. Manual Wi-Fi control uses a 700 ms command timeout. Bluetooth manual movement is stopped when the paired Bluetooth client disconnects. Speed presets apply to all three modes.
