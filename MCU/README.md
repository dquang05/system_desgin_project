# MCU firmware

The target is PlatformIO environment `upesy_wroom` for a classic ESP32 using ESP-IDF. The checked-in SDK configuration records ESP-IDF 5.4.0 and a 1 kHz FreeRTOS tick.

## Configuration

1. Open `MCU/` in PlatformIO. On a fresh checkout, copy [include/main.example.hpp](include/main.example.hpp) to `include/main.hpp`.
2. Set the Wi-Fi credentials and `UDP_TARGET_IP` to the computer running the UI. The local header is Git-ignored.
3. Apply the vehicle's calibrated tuning from the dashboard while the vehicle is idle. Select **Save** to persist the tuning in NVS.

The firmware initializes with compiled fallback gains and loads saved wheel and steering gains from NVS at boot. The deployed wheel loops use PI tuning with both derivative gains set to zero.

PlatformIO exposes Build, Upload, and Monitor for `upesy_wroom`. The serial monitor is configured for 115200 baud.

## Firmware layout

- [src/main.cpp](src/main.cpp) configures hardware, starts tasks, and handles inbound UDP and NVS storage.
- [src/motion_task.cpp](src/motion_task.cpp) owns the wheel controllers and runs every 10 ms on core 1. [src/autonomous_control.cpp](src/autonomous_control.cpp) updates steering and mission state every fifth motion cycle.
- The ADC task processes five ADC1 channels, with 20,000 conversions per second shared across the scan. Load-cell readings are reported in grams. The wheel driver uses MCPWM for motor output and PCNT for quadrature feedback.
- [src/telemetry_task.cpp](src/telemetry_task.cpp) sends a nominal 50 Hz snapshot on core 0 while Wi-Fi is connected. The receiver listens on UDP 54322. Telemetry field `e2` is the calibrated lateral estimate in millimeters and can retain the previous value when the line is lost.
- [test/](test/) contains device-level probes for ADC, HX711, motors, and Wi-Fi.

| Signal group | Example board mapping |
| --- | --- |
| Left motor PWM / IN1 / IN2 | GPIO 25 / 26 / 27 |
| Right motor PWM / IN1 / IN2 | GPIO 14 / 16 / 17 |
| Left encoder A / B | GPIO 18 / 19 |
| Right encoder A / B | GPIO 22 / 21 |
| Logical line sensors 1 through 5 | GPIO 33 / 32 / 35 / 34 / 36 |
| HX711 data / clock | GPIO 23 / 13 |
| BOOT start button / Wi-Fi enable switch | GPIO 0 / 4, active low |
