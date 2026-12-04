"""
Detailed 3D models of all electronic components and routed wire harness
for the ESP32-WROOM-32 Quad-8520 drone assembly.
"""

import math

import build123d as bd
from cad.build123d import materials

try:
    from .specs import (
        ARM_H,
        BAT_LEN,
        BAT_THK,
        BAT_WID,
        CAP_C1_POS,
        CAP_C2_POS,
        CAP_DIA,
        CAP_LEN,
        ESP32_CENTER_Y,
        ESP32_GLOBAL_Z,
        ESP32_LEN,
        ESP32_PCB_THK,
        ESP32_PIN_DROP,
        ESP32_PIN_PITCH,
        ESP32_PIN_ROW_PITCH,
        ESP32_WID,
        HUB_LEN,
        HUB_POS,
        HUB_THK,
        HUB_WID,
        LOWER_FLOOR_THK,
        LOWER_PILLAR_X,
        LOWER_PILLAR_Y_FRONT,
        LOWER_PILLAR_Y_REAR,
        MOTOR_BASE_Z,
        MOTOR_DIA,
        MOTOR_LEN,
        MOTOR_POSITIONS,
        MOTOR_SHAFT_DIA,
        MOTOR_SHAFT_LEN,
        MPU6050_LEN,
        MPU6050_POS,
        MPU6050_THK,
        MPU6050_WID,
        MT3608_LEN,
        MT3608_POS,
        MT3608_THK,
        MT3608_WID,
        PROP_DIA,
        PROP_HUB_DIA,
        PROP_HUB_H,
        PROP_Z,
        TRAY_FLOOR_THK,
        TRAY_MOUNT_Z,
    )
except ImportError:
    from specs import (
        ARM_H,
        BAT_LEN,
        BAT_THK,
        BAT_WID,
        CAP_C1_POS,
        CAP_C2_POS,
        CAP_DIA,
        CAP_LEN,
        ESP32_CENTER_Y,
        ESP32_GLOBAL_Z,
        ESP32_LEN,
        ESP32_PCB_THK,
        ESP32_PIN_DROP,
        ESP32_PIN_PITCH,
        ESP32_PIN_ROW_PITCH,
        ESP32_WID,
        HUB_LEN,
        HUB_POS,
        HUB_THK,
        HUB_WID,
        LOWER_FLOOR_THK,
        LOWER_PILLAR_X,
        LOWER_PILLAR_Y_FRONT,
        LOWER_PILLAR_Y_REAR,
        MOTOR_BASE_Z,
        MOTOR_DIA,
        MOTOR_LEN,
        MOTOR_POSITIONS,
        MOTOR_SHAFT_DIA,
        MOTOR_SHAFT_LEN,
        MPU6050_LEN,
        MPU6050_POS,
        MPU6050_THK,
        MPU6050_WID,
        MT3608_LEN,
        MT3608_POS,
        MT3608_THK,
        MT3608_WID,
        PROP_DIA,
        PROP_HUB_DIA,
        PROP_HUB_H,
        PROP_Z,
        TRAY_FLOOR_THK,
        TRAY_MOUNT_Z,
    )


def _wire_segment(p0, p1, radius, color, label):
    """Create a cylindrical wire segment from p0 to p1 without self-intersections."""
    v = bd.Vector(*p1) - bd.Vector(*p0)
    length = v.length
    if length < 1e-4:
        return None
    mid = (bd.Vector(*p0) + bd.Vector(*p1)) * 0.5
    plane = bd.Plane(origin=mid, z_dir=v.normalized())
    seg = bd.Location(plane) * bd.Cylinder(radius, length)
    seg.color = color
    seg.label = label
    return seg


def _wire_path(points, radius, color, label):
    """Build a multi-segment wire harness path along waypoints."""
    children = []
    for idx in range(len(points) - 1):
        seg = _wire_segment(points[idx], points[idx + 1], radius, color, f"{label}_{idx}")
        if seg is not None:
            children.append(seg)
    return bd.Compound(children=children, label=label)


def create_battery():
    """R-Line 1S 3.7V 500mAh 95C LiPo (57 x 18 x 8.5 mm) in lower cradle."""
    z_center = LOWER_FLOOR_THK + BAT_THK * 0.5
    cell = bd.Pos(0.0, 0.0, z_center) * bd.Box(BAT_WID, BAT_LEN, BAT_THK)
    cell.label = "lipo_1s_500mah_cell"
    cell.color = "#111827"

    # Non-overlapping thin label plate on top of battery
    label_wrap = bd.Pos(0.0, 0.0, LOWER_FLOOR_THK + BAT_THK + 0.08) * bd.Box(BAT_WID - 2.0, 28.0, 0.12)
    label_wrap.label = "rline_wrap"
    label_wrap.color = "#dc2626"

    return bd.Compound(children=[cell, label_wrap], label="battery_1s_500mah")


def create_mt3608():
    """MT3608 5V boost converter (26 x 12 x 4.5 mm) on rear-left avionics tray."""
    z0 = TRAY_MOUNT_Z + TRAY_FLOOR_THK
    cx, cy = MT3608_POS
    pcb_h = 1.4
    pcb = bd.Pos(cx, cy, z0 + pcb_h * 0.5) * bd.Box(MT3608_WID, MT3608_LEN, pcb_h)
    pcb.material = materials.soldermask("blue")
    pcb.label = "mt3608_pcb"

    # Inductor & trimpot bring total thickness to exact 4.5 mm
    ind_h = MT3608_THK - pcb_h
    ind = bd.Pos(cx - 1.5, cy + 4.0, z0 + pcb_h + ind_h * 0.5) * bd.Box(5.5, 5.5, ind_h)
    ind.color = "#1e293b"
    ind.label = "mt3608_inductor"

    pot = bd.Pos(cx + 2.5, cy - 6.0, z0 + pcb_h + ind_h * 0.5) * bd.Box(4.0, 6.5, ind_h)
    pot.color = "#2563eb"
    pot.label = "mt3608_trimpot"

    return bd.Compound(children=[pcb, ind, pot], label="mt3608_boost")


def create_xt30_mosfet_hub():
    """Female XT30 + 4x AOD403 P-MOSFET power hub (22 x 11 x 5 mm) on rear-right tray."""
    z0 = TRAY_MOUNT_Z + TRAY_FLOOR_THK
    cx, cy = HUB_POS

    # Rear XT30 female housing (yellow) + soldered MOSFET/diode/resistor power bus envelope
    xt30 = bd.Pos(cx, cy - HUB_LEN * 0.5 + 5.0, z0 + HUB_THK * 0.5) * bd.Box(HUB_WID, 10.0, HUB_THK)
    xt30.color = "#eab308"
    xt30.label = "xt30_female"

    bus = bd.Pos(cx, cy + 5.0, z0 + HUB_THK * 0.5) * bd.Box(HUB_WID, HUB_LEN - 10.0, HUB_THK - 0.4)
    bus.color = "#0f172a"
    bus.label = "mosfet_power_bus"

    return bd.Compound(children=[xt30, bus], label="xt30_mosfet_hub")


def create_mpu6050():
    """MPU-6050 GY-521 IMU (20 x 17 x 3 mm) mounted flat at CoG (+Y Forward, +X Right)."""
    z0 = TRAY_MOUNT_Z + TRAY_FLOOR_THK
    cx, cy = MPU6050_POS
    pcb_h = 1.6
    pcb = bd.Pos(cx, cy, z0 + pcb_h * 0.5) * bd.Box(MPU6050_WID, MPU6050_LEN, pcb_h)
    pcb.material = materials.soldermask("blue")
    pcb.label = "mpu6050_pcb"

    ic_h = MPU6050_THK - pcb_h
    ic = bd.Pos(cx, cy, z0 + pcb_h + ic_h * 0.5) * bd.Box(4.0, 4.0, ic_h)
    ic.color = "#090d16"
    ic.label = "mpu6050_ic"

    # Visual +Y Forward orientation bar on PCB
    fwd_mark = bd.Pos(cx, cy + MPU6050_LEN * 0.5 - 2.0, z0 + pcb_h + 0.15) * bd.Box(6.0, 1.2, 0.3)
    fwd_mark.color = "#f8fafc"
    fwd_mark.label = "mpu6050_fwd_mark"

    return bd.Compound(children=[pcb, ic, fwd_mark], label="mpu6050_gy521")


def create_capacitors():
    """Two 220uF 10V electrolytic buffer capacitors (C1 VBAT, C2 +5V) in front cradles."""
    z0 = TRAY_MOUNT_Z + TRAY_FLOOR_THK
    zc = z0 + CAP_DIA * 0.5
    caps = []
    for name, (cx, cy), color in (
        ("cap_c1_vbat_220uf", CAP_C1_POS, "#1e293b"),
        ("cap_c2_5v_220uf", CAP_C2_POS, "#0f172a"),
    ):
        can = bd.Pos(cx, cy, zc) * bd.Rotation(90, 0, 0) * bd.Cylinder(CAP_DIA * 0.5, CAP_LEN)
        can.color = color
        can.label = name
        caps.append(can)
    return bd.Compound(children=caps, label="buffer_capacitors")


def create_esp32_devkit_v1():
    """DOIT ESP32 DEVKIT V1 30-pin (51.5 x 28.5 mm) on top corner cradle."""
    z0 = ESP32_GLOBAL_Z
    cy = ESP32_CENTER_Y

    pcb = bd.Pos(0.0, cy, z0 + ESP32_PCB_THK * 0.5) * bd.Box(ESP32_WID, ESP32_LEN, ESP32_PCB_THK)
    pcb.color = "#111827"
    pcb.label = "esp32_pcb"

    # ESP-WROOM-32 RF shield & front antenna area (+Y front)
    shield = bd.Pos(0.0, cy + 9.0, z0 + ESP32_PCB_THK + 1.6) * bd.Box(18.0, 19.0, 3.2)
    shield.color = "#cbd5e1"
    shield.label = "esp_wroom32_shield"

    antenna = bd.Pos(0.0, cy + 21.5, z0 + ESP32_PCB_THK + 0.5) * bd.Box(18.0, 6.0, 1.0)
    antenna.color = "#334155"
    antenna.label = "esp32_pcb_antenna"

    # Micro-USB connector (-Y rear)
    usb = bd.Pos(0.0, cy - ESP32_LEN * 0.5 + 2.8, z0 + ESP32_PCB_THK + 1.4) * bd.Box(7.8, 5.6, 2.8)
    usb.color = "#94a3b8"
    usb.label = "esp32_micro_usb"

    # Two 15-pin 2.54 mm header rows underneath (X = ±12.7 mm)
    pins_len = 14 * ESP32_PIN_PITCH + 1.5
    pin_children = []
    for sx, pname in ((-1.0, "pins_left_power"), (+1.0, "pins_right_io")):
        strip = bd.Pos(
            sx * (ESP32_PIN_ROW_PITCH * 0.5),
            cy - 4.0,
            z0 - ESP32_PIN_DROP * 0.5,
        ) * bd.Box(0.8, pins_len, ESP32_PIN_DROP)
        strip.color = "#eab308"
        strip.label = pname
        pin_children.append(strip)

    return bd.Compound(children=[pcb, shield, antenna, usb, *pin_children], label="esp32_devkit_v1")


def create_motors_and_props():
    """Four Coreless 8520 motors and 75mm propellers (M1/M3 CCW, M2/M4 CW)."""
    items = []
    prop_blade_l = PROP_DIA * 0.5 - PROP_HUB_DIA * 0.5
    for m_key, (mx, my) in MOTOR_POSITIONS.items():
        can = bd.Pos(mx, my, MOTOR_BASE_Z + MOTOR_LEN * 0.5) * bd.Cylinder(MOTOR_DIA * 0.5, MOTOR_LEN)
        can.color = "#94a3b8"
        can.label = f"{m_key}_motor"

        shaft = bd.Pos(mx, my, MOTOR_BASE_Z + MOTOR_LEN + MOTOR_SHAFT_LEN * 0.5) * bd.Cylinder(
            MOTOR_SHAFT_DIA * 0.5, MOTOR_SHAFT_LEN
        )
        shaft.color = "#e2e8f0"
        shaft.label = f"{m_key}_shaft"

        is_ccw = m_key in ("M1_FL", "M3_RR")
        prop_color = "#0ea5e9" if is_ccw else "#f97316"

        hub = bd.Pos(mx, my, PROP_Z) * (
            bd.Cylinder(PROP_HUB_DIA * 0.5, PROP_HUB_H)
            - bd.Cylinder(MOTOR_SHAFT_DIA * 0.5 + 0.05, PROP_HUB_H + 0.4)
        )
        hub.color = prop_color
        hub.label = f"{m_key}_prop_hub"

        pitch_angle = 12.0 if is_ccw else -12.0
        b1 = bd.Pos(mx, my, PROP_Z) * bd.Rotation(pitch_angle, 0, 0) * bd.Pos(
            PROP_HUB_DIA * 0.5 + prop_blade_l * 0.5 - 0.2, 0.0, 0.0
        ) * bd.Box(prop_blade_l, 7.5, 0.8)
        b1.color = prop_color
        b1.label = f"{m_key}_blade1"

        b2 = bd.Pos(mx, my, PROP_Z) * bd.Rotation(-pitch_angle, 0, 0) * bd.Pos(
            -(PROP_HUB_DIA * 0.5 + prop_blade_l * 0.5 - 0.2), 0.0, 0.0
        ) * bd.Box(prop_blade_l, 7.5, 0.8)
        b2.color = prop_color
        b2.label = f"{m_key}_blade2"

        items.extend([can, shaft, hub, b1, b2])

    return bd.Compound(children=items, label="motors_and_props")


def create_wire_harness():
    """Routed 3D wiring harness following SCHEMATIC.md and frame cable channels."""
    z_tray = TRAY_MOUNT_Z + TRAY_FLOOR_THK + 0.6
    wires = []

    # 1. Battery XT30 pigtail (18 AWG Red/Black) -> rear notch -> tray slot -> XT30 Hub
    hx, hy = HUB_POS
    wires.append(_wire_path(
        [(+4.0, -28.5, 4.5), (+6.6, -33.2, 5.5), (+6.6, -32.2, z_tray + 1.0), (hx + 1.5, hy - 8.5, z_tray + 1.0)],
        0.65, "#ef4444", "wire_bat_vbat",
    ))
    wires.append(_wire_path(
        [(+6.2, -28.5, 4.5), (+7.8, -33.2, 5.5), (+7.8, -32.2, z_tray + 1.0), (hx + 3.0, hy - 8.5, z_tray + 1.0)],
        0.65, "#1e293b", "wire_bat_gnd",
    ))

    # 2. XT30 Hub -> MT3608 (VBAT & GND through central spine notch at Y = -21)
    mx, my = MT3608_POS
    wires.append(_wire_path(
        [(hx - 3.5, -20.5, z_tray + 1.2), (mx + 4.0, -20.5, z_tray + 1.2)],
        0.55, "#ef4444", "wire_hub_to_mt3608_vbat",
    ))
    wires.append(_wire_path(
        [(hx - 3.5, -22.5, z_tray + 1.2), (mx + 4.0, -22.5, z_tray + 1.2)],
        0.55, "#1e293b", "wire_hub_to_mt3608_gnd",
    ))

    # 3. MT3608 (+5V, GND) -> ESP32 VIN & GND (left rear pins at X = -12.7)
    wires.append(_wire_path(
        [(mx - 3.5, -19.0, z_tray + 1.5), (-12.7, -19.0, ESP32_GLOBAL_Z - 1.5)],
        0.45, "#f97316", "wire_5v_to_esp32_vin",
    ))
    wires.append(_wire_path(
        [(mx - 3.5, -21.5, z_tray + 1.5), (-12.7, -21.5, ESP32_GLOBAL_Z - 1.5)],
        0.45, "#1e293b", "wire_gnd_to_esp32",
    ))

    # 4. ESP32 -> MPU-6050 (3V3, GND, SDA GPIO21, SCL GPIO22 via side tray slots)
    ix, iy = MPU6050_POS
    for idx, (y_off, col, name) in enumerate((
        (+5.0, "#f97316", "wire_mpu_3v3"),
        (+2.5, "#1e293b", "wire_mpu_gnd"),
        (0.0, "#22c55e", "wire_mpu_sda"),
        (-2.5, "#3b82f6", "wire_mpu_scl"),
    )):
        wires.append(_wire_path(
            [(+12.7, iy + y_off, ESP32_GLOBAL_Z - 2.0), (+10.6, iy + y_off, z_tray + 1.8), (ix + 7.0, iy + y_off, z_tray + 1.2)],
            0.35, col, name,
        ))

    # 5. ESP32 PWM GPIOs (4, 16, 17, 18) -> XT30 MOSFET Hub Gates
    for idx, (y_pin, col) in enumerate((
        (-13.0, "#eab308"),
        (-15.5, "#a855f7"),
        (-18.0, "#06b6d4"),
        (-20.5, "#ec4899"),
    )):
        wires.append(_wire_path(
            [(+12.7, y_pin, ESP32_GLOBAL_Z - 2.5), (hx + 3.5, y_pin, z_tray + 2.5)],
            0.32, col, f"wire_pwm_m{idx + 1}",
        ))

    # 6. 4x Motor (+/-) Leads: Hub -> corner drop slots -> arm channels -> motor pods
    arm_routes = [
        ("M1_FL", (-10.8, +16.5), (-LOWER_PILLAR_X, +LOWER_PILLAR_Y_FRONT)),
        ("M2_FR", (+10.8, +16.5), (+LOWER_PILLAR_X, +LOWER_PILLAR_Y_FRONT)),
        ("M3_RR", (+10.8, -28.0), (+LOWER_PILLAR_X, +LOWER_PILLAR_Y_REAR)),
        ("M4_RL", (-10.8, -28.0), (-LOWER_PILLAR_X, +LOWER_PILLAR_Y_REAR)),
    ]
    for m_key, drop_xy, root_xy in arm_routes:
        mx_pos, my_pos = MOTOR_POSITIONS[m_key]
        dx_dir = mx_pos - root_xy[0]
        dy_dir = my_pos - root_xy[1]
        d_len = math.hypot(dx_dir, dy_dir)
        ux, uy = dx_dir / d_len, dy_dir / d_len
        pod_entry = (mx_pos - ux * 5.0, my_pos - uy * 5.0)
        # Positive (white/red) upper wire and Negative (black) lower wire stacked in arm channel
        wires.append(_wire_path(
            [
                (hx + 2.0, hy + 4.0, z_tray + 1.5),
                (drop_xy[0], drop_xy[1], z_tray + 0.8),
                (drop_xy[0], drop_xy[1], ARM_H - 0.9),
                (drop_xy[0], root_xy[1], ARM_H - 0.9),
                (root_xy[0], root_xy[1], ARM_H - 0.9),
                (pod_entry[0], pod_entry[1], ARM_H - 0.9),
                (mx_pos, my_pos, 1.5),
            ],
            0.40, "#f8fafc", f"wire_{m_key}_pos",
        ))
        wires.append(_wire_path(
            [
                (hx + 2.0, hy + 2.0, z_tray + 0.8),
                (drop_xy[0], drop_xy[1], z_tray + 0.2),
                (drop_xy[0], drop_xy[1], ARM_H - 1.9),
                (drop_xy[0], root_xy[1], ARM_H - 1.9),
                (root_xy[0], root_xy[1], ARM_H - 1.9),
                (pod_entry[0], pod_entry[1], ARM_H - 1.9),
                (mx_pos, my_pos, 0.8),
            ],
            0.40, "#0f172a", f"wire_{m_key}_neg",
        ))

    return bd.Compound(children=wires, label="wire_harness")
