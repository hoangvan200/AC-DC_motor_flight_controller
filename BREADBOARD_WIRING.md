# Wiring & Hardware Assembly Guide
## ESP32-C3 SuperMini Plus &bull; 4x Coreless 8520 Quadcopter (75mm Props)

This guide details the assembly and wiring for the 4-motor Coreless 8520 drone controller using an external-charged **R-Line 3.7V 500mAh 95C** LiPo, **XT30** connector, **MT3608** boost converter, **MPU-6050** IMU, **GY-MP280 (BMP280)** barometer, and **4x AOD403** P-MOSFETs.

> [!CAUTION]
> **Power & Current Safety:**
> 1. **Trim MT3608 BEFORE connecting ESP32:** Power MT3608 from the battery alone first and adjust its potentiometer with a multimeter until `OUT+ = 5.00V`. Factory-default output can exceed 15V and burn the ESP32.
> 2. **Do NOT run `VBAT` or motor current through a breadboard:** 4x Coreless 8520 motors with 75mm propellers draw **8–12A peak**. Use `18–20 AWG` soldered/perfboard power buses for `J1` $\rightarrow$ `VBAT` $\rightarrow$ `Q1–Q4 [S]` and motor return `GND`. Use breadboard/Dupont wires only for low-current logic (`GPIO`, `I2C`, `5V VIN`).

---

## 1. Component Pinouts

### AOD403 (D403) P-MOSFET `[ G - D - S ]` (TO-252 / TO-251)
- **Pin 1 (Left) `[ G ]` Gate:** Connects to ESP32-C3 PWM GPIO (`3, 4, 5, or 10`) + `10kΩ` pull-up to `VBAT`.
  - **LOW (0V)** = Motor **ON**, **HIGH (3.3V)** = Motor **OFF**.
- **Pin 2 (Center & Metal Tab) `[ D ]` Drain:** Connects to **Motor (+)** and **1N5819 Cathode (Silver/Grey stripe)**.
- **Pin 3 (Right) `[ S ]` Source:** Connects to **`VBAT` (+3.7V–4.2V)**.

### 1N5819 Schottky Flyback Diode (DO-41)
- **Silver/Grey Stripe (Cathode `K`):** Connects to **MOSFET `[ D ]` / Motor (+)**.
- **Plain Black Body Side (Anode `A`):** Connects to **`GND` / Motor (-)**.
- *Note: `1N5819` is rated 1A continuous (25A surge, 40V) with low forward drop (~0.32–0.45V) for clamping motor inductive noise and back-EMF on 8520 coreless motors.*

---

## 2. Step-by-Step Wiring

### Step 1: Battery Input (`J1` XT30) & MT3608 Boost (`U3`)
1. Solder the **2-pin XT30 connector (`J1`)** to the main high-current **`VBAT` (+)** and **`GND` (-)** distribution bus (**flat side = `+` `VBAT`**, **beveled/D-shaped side = `-` `GND`**).
2. Place **Capacitor `C1` (220µF/10V)** across `VBAT` (`+`, longer lead) and `GND` (`-`, silver stripe).
3. Wire `VBAT` and `GND` to **MT3608 `IN+` and `IN-`**.
4. **Calibrate MT3608:** Plug in the R-Line 1S battery, measure `OUT+` to `OUT-`, and adjust the trimmer screw to **`5.00V`**. Unplug the battery.
5. Place **Capacitor `C2` (220µF/10V)** across MT3608 `OUT+` (`+`) and `OUT-` (`-`).
6. Connect MT3608 `OUT+` to **ESP32-C3 SuperMini Plus `5V`** and MT3608 `OUT-` to **ESP32-C3 `GND`**.

### Step 2: MPU-6050 (GY-521) & GY-MP280 (BMP280) on Shared I2C Bus (`U4`, `U5`)
Mount the GY-521 flat near the center of gravity with **`+Y` Forward**, **`+X` Right**, **`+Z` Up**:
1. `MPU-6050 VCC` & `GY-MP280 VCC` $\rightarrow$ **ESP32-C3 `3V3`**
2. `MPU-6050 GND` & `GY-MP280 GND` $\rightarrow$ **ESP32-C3 `GND`**
3. `MPU-6050 AD0` $\rightarrow$ **ESP32-C3 `GND`** *(fixes MPU-6050 I2C address to `0x68`; GY-MP280 uses `0x76` or `0x77`)*
4. `MPU-6050 SDA` & `GY-MP280 SDA` $\rightarrow$ **ESP32-C3 `GPIO 7`**
5. `MPU-6050 SCL` & `GY-MP280 SCL` $\rightarrow$ **ESP32-C3 `GPIO 6`**
6. *(Only if your sensor breakouts lack onboard pull-ups)*: Connect `4.7kΩ` resistors (`R5`, `R6`) from `SCL` and `SDA` to `3V3`.

### Step 3: 4x AOD403 Motor Channels (`M1–M4`)
Build four identical high-side driver channels on perfboard/PCB (avoiding strapping pins `GPIO 2, 8, 9`):

| Channel | Frame Position | Spin | ESP32-C3 GPIO | MOSFET | Pull-Up (`G` to `S`) | Diode (`K` to `D`, `A` to `GND`) |
| :---: | :--- | :---: | :--- | :---: | :---: | :---: |
| **M1** | Front-Left | **CW** | **`GPIO 3`** | `Q4` (AOD403) | `R4` (10kΩ) | `D4` (1N5819) |
| **M2** | Front-Right | **CCW** | **`GPIO 4`** | `Q3` (AOD403) | `R3` (10kΩ) | `D3` (1N5819) |
| **M3** | Rear-Right | **CW** | **`GPIO 5`** | `Q2` (AOD403) | `R2` (10kΩ) | `D2` (1N5819) |
| **M4** | Rear-Left | **CCW** | **`GPIO 10`** | `Q1` (AOD403) | `R1` (10kΩ) | `D1` (1N5819) |

---

## 3. Pre-Flight Verification Procedure
1. **Continuity Check (Battery Unplugged):** Verify high resistance (no short) between `VBAT` and `GND`, and between `+5V` and `GND`.
2. **Propellers Off First:** Flash firmware, connect to Wi-Fi `ESP32-Quad-Control`, open `http://192.168.4.1`, and use **Individual Motor Test (Disarmed)** at 15–20% to verify all 4 motors match the `M1–M4` positions and CW/CCW spin directions.
3. **IMU Orientation Check:** Keep **DISARMED**, tilt the frame back (nose up $\rightarrow$ `PITCH > 0`), tilt right wing down (`ROLL > 0`), and twist clockwise (`YAW RATE > 0`). If signs are inverted, rotate the GY-521 module to match `+Y` Forward / `+X` Right.
4. **Mount 75mm Propellers:** Match CW/CCW propeller pitch to each motor's spin direction so all 4 push air **downward**.
