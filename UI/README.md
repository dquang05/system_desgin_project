# AGV dashboard

The Node.js server bridges ESP32 UDP telemetry to browser clients through Socket.IO. The dashboard displays wheel data, five line-sensor channels, load-cell readings, logs, and speed-step measurements. It also sends tuning and motion commands.

## Local setup

From `UI/server/`, install the locked dependencies with `npm ci` and start the server with `npm start`. Open `http://localhost:3000`. On Windows, [run.bat](run.bat) provides the same entry point. Charts use Chart.js from a CDN.

| Traffic | Transport | Default port |
| --- | --- | --- |
| Browser to dashboard | HTTP / Socket.IO | 3000 (`PORT`) |
| ESP32 telemetry to dashboard | UDP | 54321 (`UDP_PORT`) |
| Dashboard commands to ESP32 | UDP | 54322 |

Set the firmware's `UDP_TARGET_IP` to the dashboard host's IPv4 address and match its destination port to the server's telemetry port. If you override `UDP_PORT`, update the firmware's destination port to match. The bridge learns the ESP32 address from incoming telemetry, so wait for the first packet before issuing a command. Operate on a trusted network because UDP motion and tuning commands are unauthenticated.

The firmware accepts tuning updates while idle. The dashboard's Save command writes the current tuning to NVS. The PID test panel uses ESP32 telemetry timestamps and a ±5% band around the commanded speed to estimate settling time.
