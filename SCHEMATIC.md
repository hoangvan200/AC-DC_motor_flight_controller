# Circuit Schematic & Electrical Architecture
## ESP32-C3 SuperMini Plus &bull; 4x Coreless 8520 Quadcopter Controller

This document describes the electrical architecture for the Wi-Fi-stabilized 4-motor Coreless 8520 drone controller built around an **ESP32-C3 SuperMini Plus**, **MPU-6050 IMU**, **GY-MP280 (BMP280) Barometer**, **MT3608 5V Boost**, and **4x AOD403 P-MOSFETs**.

![Circuit Schematic](pcb/schematic.png)

---

## 1. Bill of Materials (BOM)

| Designator | Component Name | Value / Specification | Qty | Function & Notes |
| :---: | :--- | :--- | :---: | :--- |
| **J1** | Battery Connector | XT30 2-pin High-Current Connector | 1 | Connects external-charged **R-Line 3.7V 500mAh 95C** 1S LiPo (`VBAT` flat `+` / `GND` beveled `-`, 30A rated) |
| **C1, C2** | Buffer Capacitors | 220µF, 10V Electrolytic | 2 | `C1` across `VBAT`/`GND` absorbs motor surge; `C2` filters MT3608 `+5V` output |
| **U3** | Boost Converter | MT3608 DC-DC Step-Up | 1 | Boosts `VBAT` (3.0–4.2V) to stable **`+5.00V`** for ESP32 `VIN` |
| **U2** | MCU Board | ESP32-C3 SuperMini Plus (16-pin) | 1 | Single-core RISC-V @ 160MHz, 4MB Flash, 200Hz PID + 50Hz Alt-Hold, SoftAP Web UI, 4x 15kHz PWM |
| **U4** | Attitude Sensor | MPU-6050 (GY-521 Module) | 1 | 6-axis Gyro + Accel over I2C (`SDA=GPIO7`, `SCL=GPIO6`, addr `0x68`) |
| **U5** | Barometer Sensor | GY-MP280 (BMP280 Module) | 1 | Atmospheric pressure + temperature over shared I2C (`SDA=GPIO7`, `SCL=GPIO6`, addr `0x76`/`0x77`) |
| **R5, R6** | I2C Pull-Up Resistors | 4.7kΩ, 1/4W | 2 | Pull-up to `+3V3` (omit if GY-521 / GY-MP280 already populate onboard pull-ups) |
| **Q1–Q4** | High-Side P-MOSFETs | AOD403 / D403 (`-30V`, `-70A`, TO-252) | 4 | High-side switches (`[G-D-S]`) driven by `GPIO 3, 4, 5, 10` |
| **R1–R4** | Gate Pull-Up Resistors | 10kΩ, 1/4W | 4 | Pulls each MOSFET Gate `[ G ]` to `VBAT` (`[ S ]`) so motors stay OFF at boot |
| **D1–D4** | Flyback Diodes | 1N5819 (Schottky, 1A 40V, DO-41) | 4 | Clamps motor inductive back-EMF spikes with low forward drop (~0.32–0.45V); silver/grey band (`K`) to MOSFET Drain |
| **M1–M4** | DC Coreless Motors | Coreless 8520 + 75mm Propellers | 4 | Quad-X Props-In layout (`M1 FL CW`, `M2 FR CCW`, `M3 RR CW`, `M4 RL CCW`) |

---

## 2. Power Architecture & Critical Hardware Safeguards

1. **Pre-Trim MT3608 to `5.00V` Before Connecting ESP32:**
   - Factory MT3608 potentiometers often ship set above 12–20V. Connect only the battery (`J1`) to MT3608 `IN+/IN-`, measure `OUT+/OUT-` with a multimeter, and turn the trimpot until `OUT+ = 5.00V` **before** wiring to ESP32 `VIN`.
   - Using the MT3608 isolates the ESP32's AMS1117-3.3 regulator from 1S LiPo voltage sag when all four 8520 motors spin up simultaneously.
2. **High-Current Motor Bus (`8–12A` Peak):**
   - An R-Line 500mAh 95C LiPo can supply over 45A burst, and 4x Coreless 8520 motors with **75mm propellers** draw ~8–12A combined at high throttle.
   - **Do not** route `VBAT` or `M1–M4` power through breadboard spring clips or thin Dupont wires. Solder/bus `J1` $\rightarrow$ `C1` $\rightarrow$ `Q1–Q4 [S]` and motor leads with `18–20 AWG` wire; keep breadboard/Dupont wires strictly for logic (`GPIO`, `I2C`, `VIN 5V`).
3. **Flyback Diode Polarity & Thermal Check (`1N5819` Schottky):**
   - `D1–D4` are upgraded to **`1N5819`** (1A continuous / 25A peak, 40V, DO-41 axial Schottky) for lower forward drop (~0.32–0.45V) and cooler clamping of motor inductive noise/back-EMF.
   - Verify polarity before powering on: the **silver/grey band (Cathode `K`)** MUST connect to MOSFET `[ D ]` / Motor `(+)` and the **plain black body side (Anode `A`)** to `GND` / Motor `(-)`. Reversing a `1N5819` across a motor creates a near-dead short when the MOSFET turns on.
4. **AOD403 Gate Off-State Margin at `4.20V`:**
   - At full 1S charge (`VBAT = 4.20V`) and `GPIO HIGH = 3.30V`, $V_{GS} = -0.90\text{V}$, which is close to the minimum AOD403 threshold (`-1.0V`). Verify motors remain stopped when disarmed on a freshly charged pack; if slight creep occurs, drive gates via open-drain NPN level shifters or limit initial pack voltage check.

---

## 3. Pinout & Quad-X Motor Mapping

| Signal / Net | ESP32-C3 SuperMini Plus Pin | Connected Component | Notes |
| :--- | :--- | :--- | :--- |
| **`+5V`** | `5V` | `MT3608 OUT+`, `C2 (+)` | Regulated 5.00V logic supply |
| **`+3V3`** | `3V3` | `MPU-6050 VCC`, `GY-MP280 VCC`, `R5`, `R6` | Clean 3.3V sensor & I2C rail |
| **`GND`** | `GND` | `J1 (-)`, `MT3608 IN-/OUT-`, `MPU-6050 GND/AD0`, `GY-MP280 GND`, `D1–D4 (A)`, `M1–M4 (-)` | Single-point star ground |
| **`I2C_SDA`** | `GPIO 7` | `MPU-6050 SDA`, `GY-MP280 SDA`, `R6` | 400kHz shared I2C data |
| **`I2C_SCL`** | `GPIO 6` | `MPU-6050 SCL`, `GY-MP280 SCL`, `R5` | 400kHz shared I2C clock |
| **`PWM_M1`** | `GPIO 3` | `Q4 (G)`, `R4` (10kΩ to `VBAT`) | **M1 Front-Left (CW)** |
| **`PWM_M2`** | `GPIO 4` | `Q3 (G)`, `R3` (10kΩ to `VBAT`) | **M2 Front-Right (CCW)** |
| **`PWM_M3`** | `GPIO 5` | `Q2 (G)`, `R2` (10kΩ to `VBAT`) | **M3 Rear-Right (CW)** |
| **`PWM_M4`** | `GPIO 10` | `Q1 (G)`, `R1` (10kΩ to `VBAT`) | **M4 Rear-Left (CCW)** |

### MPU-6050 Mounting Convention (ENU)
Mount the GY-521 board flat on the center of the frame so that looking down from above:
- **`+Y`** points **Forward** (between M1 and M2)
- **`+X`** points **Right** (between M2 and M3)
- **`+Z`** points **Up**
- `AD0` tied to `GND` sets I2C address **`0x68`**.
