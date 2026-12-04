"""
Shared parametric dimensions, layout coordinates, and design constraints
for the ESP32-WROOM-32 Quad-8520 drone frame.

Coordinate convention (matches MPU-6050 ENU & SCHEMATIC.md):
  +X = Right
  +Y = Forward (nose)
  +Z = Up (skyward)
  Z = 0.0 mm = bottom ground contact plane of lower_frame
"""

import math

# =============================================================================
# User & Engineering Hard Constraints
# =============================================================================
MAX_DIAGONAL_WHEELBASE_MM = 152.4   # 6.0 inches max diagonal motor-to-motor
MAX_FRAME_MASS_GRAMS = 15.0         # Max plastic frame mass in grams

# Chosen True-X diagonal wheelbase: 148.0 mm (5.827 in <= 6.0 in)
# Provides >9.8 mm radial clearance from 75mm props to ESP32 corners and
# 29.65 mm tip-to-tip clearance between adjacent propellers.
DIAGONAL_WHEELBASE_MM = 148.0
MOTOR_XY_OFFSET = DIAGONAL_WHEELBASE_MM / (2.0 * math.sqrt(2.0))  # ~52.326 mm

# Motor coordinates: M1 FL (CCW), M2 FR (CW), M3 RR (CCW), M4 RL (CW)
MOTOR_POSITIONS = {
    "M1_FL": (-MOTOR_XY_OFFSET, +MOTOR_XY_OFFSET),
    "M2_FR": (+MOTOR_XY_OFFSET, +MOTOR_XY_OFFSET),
    "M3_RR": (+MOTOR_XY_OFFSET, -MOTOR_XY_OFFSET),
    "M4_RL": (-MOTOR_XY_OFFSET, -MOTOR_XY_OFFSET),
}

# =============================================================================
# User-Measured Component Dimensions (mm)
# =============================================================================
# MT3608 DC-DC Boost Converter (U3): 26 x 12 x 4.5 mm
MT3608_LEN = 26.0
MT3608_WID = 12.0
MT3608_THK = 4.5

# MPU-6050 GY-521 IMU (U4): 20 x 17 x 3 mm
MPU6050_LEN = 20.0
MPU6050_WID = 17.0
MPU6050_THK = 3.0

# R-Line 1S 3.7V 500mAh 95C LiPo Battery: 57 x 18 x 8.5 mm
BAT_LEN = 57.0
BAT_WID = 18.0
BAT_THK = 8.5

# Female XT30 + MOSFET Power Distribution Hub: 22 x 11 x 5 mm
HUB_LEN = 22.0
HUB_WID = 11.0
HUB_THK = 5.0

# =============================================================================
# Researched Standard Component Dimensions (mm)
# =============================================================================
# DOIT ESP32 DEVKIT V1 (30-pin): 51.5 x 28.5 mm PCB, 1.6 mm PCB thickness
ESP32_LEN = 51.5
ESP32_WID = 28.5
ESP32_PCB_THK = 1.6
ESP32_PIN_ROW_PITCH = 25.4   # Distance between left & right 15-pin rows
ESP32_PIN_PITCH = 2.54
ESP32_PIN_DROP = 5.8         # Uncut header pin protrusion below PCB

# Coreless 8520 Brushed DC Motor: 8.5 mm dia x 20.0 mm can, 1.0 x 5.0 mm shaft
MOTOR_DIA = 8.5
MOTOR_LEN = 20.0
MOTOR_SHAFT_DIA = 1.0
MOTOR_SHAFT_LEN = 5.0

# 75mm Micro Propeller
PROP_DIA = 75.0
PROP_HUB_DIA = 4.2
PROP_HUB_H = 3.6

# 220uF 10V Electrolytic Buffer Capacitors (C1, C2): 6.3 mm dia x 11.0 mm
CAP_DIA = 6.3
CAP_LEN = 11.0

# =============================================================================
# Frame Structural & FDM Printability Parameters (mm)
# =============================================================================
FIT_CLEARANCE = 0.25         # FDM sliding/snap clearance (0.25 mm)
WALL_MIN = 1.2               # Minimum structural wall (3 perimeters at 0.4 mm nozzle)
FLOOR_THK = 0.8              # 4 layers at 0.2 mm layer height

# Lower Frame
LOWER_FLOOR_THK = 0.8
BAT_CRADLE_LEN = BAT_LEN + 0.6
BAT_CRADLE_WID = BAT_WID + 0.6
BAT_CRADLE_WALL_H = 5.5
LOWER_PILLAR_X = 14.5        # Outside battery wall (10.5 mm) & clears ±12.1 mm rear bays
LOWER_PILLAR_Y_FRONT = 21.5  # Symmetric about ESP32 center Y = -1.5 mm
LOWER_PILLAR_Y_REAR = -24.5
TRAY_MOUNT_Z = 10.6          # Clears 0.8 + 8.5 = 9.3 mm battery top by 1.3 mm

# Aerodynamic Arm & Motor Pod
ARM_WID = 4.2                # Narrow 4.2 mm profile minimizes prop downwash drag
ARM_H = 5.4
ARM_CHANNEL_WID = 1.35       # Snug fit for 2x 1.0 mm motor leads stacked vertically
ARM_CHANNEL_DEPTH = 2.6      # Top-open channel: Z = 2.8 .. 5.4 mm

POD_BORE_DIA = 8.60          # Snug slip/press fit for 8.5 mm motor can
POD_WALL = 1.20              # OD = 11.00 mm
POD_OUTER_DIA = POD_BORE_DIA + 2.0 * POD_WALL
POD_BOTTOM_LIP = 3.2         # Supports motor base with 5.6 mm wire/cooling core
POD_H = 17.5                 # Grips 14.3 mm of 20 mm motor can; top 5.7 mm exposed
POD_SKID_DIA = 13.0          # Integrated 45-deg flared landing pad under each pod

# Avionics Tray (local Z=0 rests at Z=TRAY_MOUNT_Z in assembly)
TRAY_FLOOR_THK = 1.2
TRAY_WIDTH = 29.6            # Matches pillar span (27 mm) + 2.6 mm
TRAY_LEN = 62.0              # Y_local from -35.0 to +27.0 mm

# Component Centers in Global XY (mounted inside |X| <= 12.1 mm between ESP32 pins)
MT3608_POS = (-6.1, -21.0)   # Rear-Left under ESP32 VIN/GND (-12.1 .. -0.1 mm)
HUB_POS = (+6.6, -21.0)      # Rear-Right under ESP32 PWM GPIOs (+1.1 .. +12.1 mm)
MPU6050_POS = (0.0, +3.5)    # Centered near CoG, +Y Forward, +X Right
CAP_C1_POS = (+6.0, +20.5)   # Front-Right VBAT buffer capacitor
CAP_C2_POS = (-6.0, +20.5)   # Front-Left +5V buffer capacitor

ESP32_CENTER_Y = -1.5        # USB at -27.25 mm (rear), Wi-Fi antenna at +24.25 mm (front)
ESP32_TRAY_Z = 9.2           # Uncut 5.8mm pins end at 3.4 mm; C1/C2 top at 7.5 mm
ESP32_GLOBAL_Z = TRAY_MOUNT_Z + ESP32_TRAY_Z  # 19.8 mm
MOTOR_BASE_Z = POD_BOTTOM_LIP                 # 3.2 mm
PROP_Z = MOTOR_BASE_Z + MOTOR_LEN + 3.6       # 26.8 mm (2.2 mm above ESP32 shield)
