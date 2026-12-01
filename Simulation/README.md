# MATLAB simulation

Open this workspace as the MATLAB current folder. [main.m](main.m) simulates the differential-drive vehicle on the drawn route and asks for a red or blue branch. [motor_response.m](motor_response.m) uses Control System Toolbox to analyze continuous-time closed-loop motor step responses.

## Route model

The model uses a 246 mm wheel track, 40 mm wheel radius, and 176 mm sensor offset ahead of the axle. The route loop uses a nominal 0.20 s sample period. It advances the motor and vehicle models in 0.03 s integration steps.

- [plot_track.m](plot_track.m) draws the route. [get_e2.m](get_e2.m) selects the active segment and computes signed lateral error along the sensor-array axis.
- [tracking_line.m](tracking_line.m) maps lateral error to wheel angular-speed targets in rad/s. The motor controllers convert those targets to RPM, apply PWM limits, and integrate the first-order motor models.
- [dynamic_tf.m](dynamic_tf.m) integrates vehicle position in millimeters and heading in radians.

## Saved results

The scripts write [main_simulation_results.txt](main_simulation_results.txt) and [motor_simulation_results.txt](motor_simulation_results.txt) in the current folder. The checked-in snapshots are historical results. See the [vehicle acceptance criteria](../README.md#vehicle-acceptance-criteria) for the physical AGV limits.
