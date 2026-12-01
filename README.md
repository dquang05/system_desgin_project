# ESP32 Line-Following Cargo AGV

This mechatronics design project builds an automated guided vehicle (AGV) for transporting cargo along a 26 mm guide line. The chassis and drivetrain are designed to carry payloads, and the control system emphasizes stable transport and fast response to steering and wheel-speed commands.

The ESP32 uses five analog line sensors and two wheel encoders for guidance and speed control. At pickup, an HX711 load cell classifies nominal 1 kg and 2 kg payloads so the vehicle can select the corresponding delivery branch. A local dashboard provides telemetry, wheel-speed tests, and tuning.

[Watch the real-world vehicle test (MP4)](Results/real_test.mp4)

## Vehicle acceptance criteria

| Metric | Limit |
| --- | --- |
| Guide line width | 26 mm |
| Peak absolute lateral offset from the line center to the sensor-array center | < 13 mm |
| Wheel-speed PI steady-state error | < 5% |
| Wheel-speed PI settling time | < 200 ms |
| Wheel-speed PI overshoot (OS) | < 2% |

The lateral limit keeps the sensor-array center inside the guide line throughout the acceptance run. The deployed wheel PI gains are tuned on the vehicle and restored from ESP32 non-volatile storage (NVS) at boot. The firmware constants provide first-boot defaults.

## Vehicle telemetry

The AGV started with its heading 45° off the guide-line direction. During initial line acquisition, the firmware's lateral estimate `e2` started near +22 mm. After entering the ±13 mm band, the estimate stayed within it for the rest of the recorded trace.

![Estimated lateral tracking error during the 45-degree start](Results/e2.png)

The left and right wheels run near 120 RPM (about 500 mm/s) for several intervals.

![Left and right wheel angular speeds in RPM](Results/rpm.png)

![Left and right wheel linear speeds in millimeters per second](Results/velocity.png)

The dashboard's separate PID test records target and measured RPM for step-response metrics. The historical MATLAB runs recorded a 23.2498 mm peak offset and wheel settling times of 208.5 ms and 219.2 ms. See the [simulation reports](Simulation/README.md#saved-results).

## Workspaces

| Path | Purpose |
| --- | --- |
| [MCU](MCU/README.md) | PlatformIO firmware for a uPesy ESP32 WROOM board using ESP-IDF 5.4, FreeRTOS, and C++17 |
| [Simulation](Simulation/README.md) | MATLAB route simulation and motor step-response analysis |
| [UI](UI/README.md) | Node.js UDP-to-Socket.IO bridge and browser dashboard |
| [hardware](hardware/) | KiCad main-board and line-sensor-board designs |
| [3D_Model](3D_Model/) | SolidWorks assemblies and mechanical parts |

The nominal firmware rates are 100 Hz for wheel-speed control, 20 Hz for autonomous steering, and 50 Hz for telemetry. Telemetry goes to the dashboard on UDP 54321, and commands return to the ESP32 on UDP 54322. The web dashboard defaults to HTTP 3000.
