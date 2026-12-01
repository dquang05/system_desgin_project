# AGENTS.md

## Firmware boundaries

- Target the uPesy ESP32 WROOM with PlatformIO, ESP-IDF 5.4 APIs, and C++17. Keep source registration explicit in component CMake files and put intentional SDK overrides in `sdkconfig.defaults`.
- Keep task creation and shared-state coordination in `src/`. Library components expose drivers or control logic to their owning tasks. Pass board configuration into drivers.
- Treat `include/main.hpp` as private local configuration. Keep `include/main.example.hpp` complete and use placeholders for credentials and network addresses.
- Keep the UDP JSON names, array ordering, and NVS namespace, keys, and blob layouts compatible. Coordinate protocol changes with the UI.

## Real-time control

- Preserve the nominal 10 ms motion period, 50 ms steering period, task priorities and affinity, encoder scaling, and drive/stop transitions unless the task requests a change.
- Give the motion task ownership of the wheel controllers. Copy inter-task state in short critical sections and do control calculations, serialization, and I/O outside the locks.
- Keep periodic control loops and ISRs allocation-free. Use matching task and ISR critical-section APIs, and use blocking I/O, scheduling delays, or event waits to avoid busy polling.
- `adc_continuous_read()` takes milliseconds. Convert FreeRTOS ticks at the ADC driver boundary. Review sample freshness and logical sensor ordering when changing DMA code.
- Document units, signal polarity, calibration assumptions, and externally visible behavior in English. Check pin assignments against the board and the local configuration before remapping.
- Leave GPIO 6 through 11 reserved for flash. Use GPIO 34, 35, 36, and 39 as inputs and account for external bias when needed. Check boot strapping when changing circuits on strapping pins.
- Run build, upload, monitoring, or hardware tests only when requested.
