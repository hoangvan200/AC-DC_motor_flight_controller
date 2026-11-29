# ESP32-WROOM-32 DevKit V1 Quad-8520 Flight Controller

Wi-Fi SoftAP low-latency WebSocket flight controller and 200Hz PID attitude stabilizer for a brushed 4-motor Coreless 8520 quadcopter, built with **PlatformIO + ESP-IDF 6.1.0**.

## Hardware Architecture
- **MCU:** DOIT ESP32 DEVKIT V1 (ESP32-WROOM-32, 4MB Flash)
- **IMU:** MPU-6050 (GY-521) over 400kHz I2C (`SDA=GPIO21`, `SCL=GPIO22`, addr `0x68`, ENU `+Y` Forward / `+X` Right / `+Z` Up)
- **Motors & Props:** 4x Coreless 8520 brushed motors with 75mm propellers (`M1 FL CW=GPIO4`, `M2 FR CCW=GPIO16`, `M3 RR CW=GPIO17`, `M4 RL CCW=GPIO18`)
- **Power Stage:** 4x AOD403 P-MOSFET high-side switches (`10kΩ` gate pull-up to `VBAT`) + 4x `1N5819` Schottky flyback diodes (DO-41)
- **Battery & Logic Supply:** R-Line 1S 3.7V 500mAh 95C LiPo via **XT30** connector $\rightarrow$ `220µF/10V` buffer $\rightarrow$ **MT3608** 5.00V Boost $\rightarrow$ `220µF/10V` filter $\rightarrow$ ESP32 `VIN`

See [SCHEMATIC.md](SCHEMATIC.md) and [BREADBOARD_WIRING.md](BREADBOARD_WIRING.md) for full electrical details and [pcb/project_d.kicad_sch](pcb/project_d.kicad_sch).

## Firmware Features
- **200Hz Attitude Stabilization:** Complementary-filtered roll/pitch + gyro rate D-term + yaw rate PID controller with Quad-X mixer and slew-rate soft-start limiter (`src/flight_ctrl.c`).
- **Low-Latency WebSocket Control (`/ws`):** `TCP_NODELAY`, `WIFI_PS_NONE`, `19.5 dBm` SoftAP (`ESP32-Quad-Control`, `http://192.168.4.1`), non-blocking `MSG_DONTWAIT` RFC-6455 telemetry push every **50ms (20Hz)**.
- **Landscape Multi-Touch Mobile HUD (`src/web_ui.h`):**
  - Left: Auto-centering multi-touch Roll/Pitch virtual joystick with configurable center expo.
  - Center: Attitude HUD, 4x motor output bars, RSSI dBm + RTT latency monitor, and 2-tier weak-signal warnings (`-72 dBm` yellow / `-82 dBm` red + audio/haptic alerts).
  - Right: Sticky `BASE` throttle + auto-return `BOOST` climb slider, auto-centering `YAW` slider, `ARM/DISARM`, `CALIB IMU`, `SETTINGS` (NVS-persisted PID, Trim, Expo, Max Throttle & Disarmed Motor Test), and `EMERGENCY STOP`.
- **Safety Interlocks & Failsafes:** Single-controller lock while armed, `800ms` watchdog initiating self-leveling **Soft Auto-Land** (`18%/s` ramp down), `55°` tilt cutoff, IMU health cutoff, and instant `/stop` override.

## Build & Flash
```bash
pio run
pio run -t upload --upload-port COM11
```
