"""
Parametric 3D-printable aerodynamic frame for the ESP32-WROOM-32 Quad-8520 drone.

Two-part support-free FDM assembly:
  1. lower_frame   : Aerodynamic 4-arm X-chassis, 8520 split-clamp pods, landing skids,
                     top-open motor wire channels, ventilated battery bay, and 4 corner pins.
  2. avionics_tray : Skeletonized upper electronics deck with cradles for MT3608,
                     XT30+MOSFET hub, MPU-6050 (CoG), 2x 220uF capacitors, wire pass-throughs,
                     and elevated 4-corner snap cradle for DOIT ESP32 DEVKIT V1.
  3. drone_frame   : Combined plastic airframe assembly (PETG FDM, <= 15 g, <= 6 in diagonal).

Check: cad model dfm "$ID" --process printing --technology fdm --material petg --layer-height 0.2
"""

import math

import build123d as bd
from bd_materials import plastics, processes
from cad import model

try:
    from .specs import (
        ARM_CHANNEL_DEPTH,
        ARM_CHANNEL_WID,
        ARM_H,
        ARM_WID,
        BAT_CRADLE_LEN,
        BAT_CRADLE_WALL_H,
        BAT_CRADLE_WID,
        CAP_C1_POS,
        CAP_C2_POS,
        CAP_DIA,
        CAP_LEN,
        DIAGONAL_WHEELBASE_MM,
        ESP32_CENTER_Y,
        ESP32_LEN,
        ESP32_TRAY_Z,
        ESP32_WID,
        FIT_CLEARANCE,
        HUB_LEN,
        HUB_POS,
        HUB_WID,
        LOWER_FLOOR_THK,
        LOWER_PILLAR_X,
        LOWER_PILLAR_Y_FRONT,
        LOWER_PILLAR_Y_REAR,
        MAX_DIAGONAL_WHEELBASE_MM,
        MAX_FRAME_MASS_GRAMS,
        MOTOR_POSITIONS,
        MPU6050_LEN,
        MPU6050_POS,
        MPU6050_WID,
        MT3608_LEN,
        MT3608_POS,
        MT3608_WID,
        POD_BORE_DIA,
        POD_BOTTOM_LIP,
        POD_H,
        POD_OUTER_DIA,
        POD_SKID_DIA,
        TRAY_FLOOR_THK,
        TRAY_MOUNT_Z,
        WALL_MIN,
    )
except ImportError:
    from specs import (
        ARM_CHANNEL_DEPTH,
        ARM_CHANNEL_WID,
        ARM_H,
        ARM_WID,
        BAT_CRADLE_LEN,
        BAT_CRADLE_WALL_H,
        BAT_CRADLE_WID,
        CAP_C1_POS,
        CAP_C2_POS,
        CAP_DIA,
        CAP_LEN,
        DIAGONAL_WHEELBASE_MM,
        ESP32_CENTER_Y,
        ESP32_LEN,
        ESP32_TRAY_Z,
        ESP32_WID,
        FIT_CLEARANCE,
        HUB_LEN,
        HUB_POS,
        HUB_WID,
        LOWER_FLOOR_THK,
        LOWER_PILLAR_X,
        LOWER_PILLAR_Y_FRONT,
        LOWER_PILLAR_Y_REAR,
        MAX_DIAGONAL_WHEELBASE_MM,
        MAX_FRAME_MASS_GRAMS,
        MOTOR_POSITIONS,
        MPU6050_LEN,
        MPU6050_POS,
        MPU6050_WID,
        MT3608_LEN,
        MT3608_POS,
        MT3608_WID,
        POD_BORE_DIA,
        POD_BOTTOM_LIP,
        POD_H,
        POD_OUTER_DIA,
        POD_SKID_DIA,
        TRAY_FLOOR_THK,
        TRAY_MOUNT_Z,
        WALL_MIN,
    )


def _apply_frame_material(part):
    """Apply PETG FDM material and dark slate-carbon visual finish."""
    part.material = plastics.petg(process=processes.fdm(layer_height_mm=0.2))
    part.color = "#1f2937"
    return part


def _box_at(x, y, z_min, lx, ly, lz):
    """Create a box centered at (x, y) spanning [z_min, z_min + lz]."""
    return bd.Pos(x, y, z_min + lz * 0.5) * bd.Box(lx, ly, lz)


def _cyl_at(x, y, z_min, radius, height):
    """Create a vertical cylinder centered at (x, y) spanning [z_min, z_min + height]."""
    return bd.Pos(x, y, z_min + height * 0.5) * bd.Cylinder(radius, height)


def _build_streamlined_arm(start_xy, end_xy):
    """Build one aerodynamic arm with an integrated top-open wire channel."""
    sx, sy = start_xy
    ex, ey = end_xy
    dx, dy = ex - sx, ey - sy
    length = math.hypot(dx, dy)
    angle_deg = math.degrees(math.atan2(dy, dx))

    # Cross-section in YZ plane, extruded along +X from 0 to length:
    # Bottom bed-contact 2.4 mm -> 45-deg flare to 4.2 mm -> chamfered crown (>=1.05 mm wall).
    hw = ARM_WID * 0.5           # 2.1 mm
    hbw = 1.2                    # bottom contact half-width
    chw = ARM_CHANNEL_WID * 0.5  # 0.675 mm
    cz = ARM_H - ARM_CHANNEL_DEPTH  # 2.8 mm channel floor

    pts = [
        (-hbw, 0.0),
        (hbw, 0.0),
        (hw, hw - hbw),          # 45-deg lower chamfer (0.9 mm)
        (hw, ARM_H - 0.5),
        (hw - 0.35, ARM_H),      # aerodynamic top bevel (wall = 1.075 mm >= 0.8 mm)
        (chw, ARM_H),
        (chw, cz),
        (-chw, cz),
        (-chw, ARM_H),
        (-(hw - 0.35), ARM_H),
        (-hw, ARM_H - 0.5),
        (-hw, hw - hbw),
    ]
    yz_face = bd.Plane.YZ * bd.Face(bd.Polyline(*pts, close=True))
    arm_local = bd.extrude(yz_face, length, dir=(1, 0, 0))

    return bd.Pos(sx, sy, 0.0) * bd.Rotation(0, 0, angle_deg) * arm_local


def _build_motor_pod(mx, my):
    """Build a split-clamp 8520 motor pod with cooling base and integrated landing skid."""
    r_outer = POD_OUTER_DIA * 0.5
    r_bore = POD_BORE_DIA * 0.5
    r_skid = POD_SKID_DIA * 0.5
    r_cool = 2.8  # 5.6 mm bottom hole for cooling + wire exit

    # Outer cylindrical shell + 45-deg flared landing skid cone at base
    shell = _cyl_at(0.0, 0.0, 0.0, r_outer, POD_H)
    skid_cone = bd.Pos(0.0, 0.0, (r_skid - r_outer) * 0.5 + 0.4) * bd.Cone(
        r_skid, r_outer, (r_skid - r_outer) + 0.8
    )
    pod = shell + skid_cone

    # Motor bore (from POD_BOTTOM_LIP up to POD_H) and bottom cooling/wire port
    bore = _cyl_at(0.0, 0.0, POD_BOTTOM_LIP, r_bore, POD_H - POD_BOTTOM_LIP + 0.5)
    cool_hole = _cyl_at(0.0, 0.0, -0.2, r_cool, POD_BOTTOM_LIP + 0.6)
    pod = pod - bore - cool_hole

    # Orientation angles toward center (for wire slot) and outward (for split clamp)
    to_center_deg = math.degrees(math.atan2(-my, -mx))
    outward_deg = to_center_deg + 180.0

    # Inward radial wire slot linking bottom motor port to arm wire channel
    wire_slot = bd.Rotation(0, 0, to_center_deg) * bd.Pos(r_outer * 0.5 + 1.0, 0.0, 3.0) * bd.Box(
        r_outer + 2.0, 1.8, 5.2
    )
    # Outward vertical split-clamp slot for elastic grip on 8.5 mm motor can
    clamp_slot = bd.Rotation(0, 0, outward_deg) * bd.Pos(r_outer * 0.5 + 0.5, 0.0, 11.5) * bd.Box(
        r_outer + 2.0, 1.0, 13.0
    )
    pod = pod - wire_slot - clamp_slot

    return bd.Pos(mx, my, 0.0) * pod


@model
def lower_frame():
    """Lower structural airframe: 4 streamlined arms, 8520 pods, battery bay, and 4 tray pillars."""
    parts = []

    # 1. Central ventilated battery cradle (57.6 x 18.6 mm cavity, 0.8 mm floor)
    outer_w = BAT_CRADLE_WID + 2.0 * WALL_MIN   # 21.0 mm
    outer_l = BAT_CRADLE_LEN + 2.0 * WALL_MIN   # 60.0 mm

    # Skeletonized floor frame with weight-saving cutouts
    floor_base = _box_at(0.0, 0.0, 0.0, outer_w, outer_l, LOWER_FLOOR_THK)
    # Cut two large central ventilation/weight-reduction windows, leaving front/mid/rear cross-ribs
    win_front = _box_at(0.0, +13.5, -0.2, BAT_CRADLE_WID - 4.0, 18.0, LOWER_FLOOR_THK + 0.4)
    win_rear = _box_at(0.0, -13.5, -0.2, BAT_CRADLE_WID - 4.0, 18.0, LOWER_FLOOR_THK + 0.4)
    floor = floor_base - win_front - win_rear
    parts.append(floor)

    # Battery side rails (left/right) with central 14 mm Velcro strap cutout
    rail_x = (BAT_CRADLE_WID + WALL_MIN) * 0.5
    for sx in (-1.0, 1.0):
        # Front and rear side rail segments leaving open central strap pass-through (Y = -7..+7 mm)
        parts.append(_box_at(sx * rail_x, +18.5, 0.0, WALL_MIN, 23.0, BAT_CRADLE_WALL_H))
        parts.append(_box_at(sx * rail_x, -18.5, 0.0, WALL_MIN, 23.0, BAT_CRADLE_WALL_H))

    # Front battery stop wall and rear stop wall (with right-side XT30 cable exit notch)
    stop_y = (BAT_CRADLE_LEN + WALL_MIN) * 0.5
    parts.append(_box_at(0.0, +stop_y, 0.0, outer_w, WALL_MIN, BAT_CRADLE_WALL_H))
    rear_wall = _box_at(0.0, -stop_y, 0.0, outer_w, WALL_MIN, BAT_CRADLE_WALL_H)
    xt30_exit = _box_at(+4.5, -stop_y, LOWER_FLOOR_THK, 8.5, WALL_MIN + 1.0, BAT_CRADLE_WALL_H)
    parts.append(rear_wall - xt30_exit)

    # 2. Four corner mounting pillars + alignment pins + bridges to battery cradle
    pillars = [
        (-LOWER_PILLAR_X, +LOWER_PILLAR_Y_FRONT),
        (+LOWER_PILLAR_X, +LOWER_PILLAR_Y_FRONT),
        (+LOWER_PILLAR_X, +LOWER_PILLAR_Y_REAR),
        (-LOWER_PILLAR_X, +LOWER_PILLAR_Y_REAR),
    ]
    for px, py in pillars:
        # Vertical pillar column (3.6 x 3.6 mm)
        parts.append(_box_at(px, py, 0.0, 3.6, 3.6, TRAY_MOUNT_Z))
        # Top alignment pin (dia 2.0 mm, height 2.0 mm) for avionics_tray snap/register
        parts.append(_cyl_at(px, py, TRAY_MOUNT_Z, 1.0, 2.0))
        # Structural bridge tying pillar rigidly to battery wall
        bx = (px + math.copysign(rail_x, px)) * 0.5
        bw = abs(px - math.copysign(rail_x, px)) + 1.4
        parts.append(_box_at(bx, py, 0.0, bw, 3.6, ARM_H))

    # 3. Four aerodynamic arms + motor pods
    arm_roots = [
        (-LOWER_PILLAR_X, +LOWER_PILLAR_Y_FRONT),
        (+LOWER_PILLAR_X, +LOWER_PILLAR_Y_FRONT),
        (+LOWER_PILLAR_X, +LOWER_PILLAR_Y_REAR),
        (-LOWER_PILLAR_X, +LOWER_PILLAR_Y_REAR),
    ]
    motor_keys = ["M1_FL", "M2_FR", "M3_RR", "M4_RL"]
    for root_xy, m_key in zip(arm_roots, motor_keys):
        m_xy = MOTOR_POSITIONS[m_key]
        parts.append(_build_streamlined_arm(root_xy, m_xy))
        parts.append(_build_motor_pod(*m_xy))

    # Fuse into one clean printable solid, then trim inner motor bore cleanly
    body = parts[0]
    for p in parts[1:]:
        body = body + p

    # Ensure motor bores remain unobstructed where arms join pods
    for m_key in motor_keys:
        mx, my = MOTOR_POSITIONS[m_key]
        body = body - _cyl_at(mx, my, POD_BOTTOM_LIP, POD_BORE_DIA * 0.5, POD_H)

    # Hard geometry assertions
    m1 = MOTOR_POSITIONS["M1_FL"]
    m3 = MOTOR_POSITIONS["M3_RR"]
    diag = math.hypot(m3[0] - m1[0], m3[1] - m1[1])
    assert diag <= MAX_DIAGONAL_WHEELBASE_MM + 1e-6, f"Diagonal {diag:.2f} > {MAX_DIAGONAL_WHEELBASE_MM}"
    assert abs(diag - DIAGONAL_WHEELBASE_MM) < 1e-3, f"Diagonal {diag:.3f} != {DIAGONAL_WHEELBASE_MM}"

    body.label = "lower_frame"
    _apply_frame_material(body)
    return body


@model
def avionics_tray():
    """Upper skeletonized electronics deck + ESP32 4-corner cradle, built flat at Z=0 for FDM."""
    parts = []
    cuts = []

    # 1. Perimeter truss frame & central crossbars (Y = -36.0 to +28.0 mm)
    y_min, y_max = -36.0, 28.0
    tray_len = y_max - y_min
    tray_yc = (y_min + y_max) * 0.5
    outer_w = 29.0  # spans X = -14.5 to +14.5 mm between corner sockets

    floor_plate = _box_at(0.0, tray_yc, 0.0, outer_w, tray_len, TRAY_FLOOR_THK)

    # Cut cooling & weight-saving windows under MT3608, XT30 Hub, MPU-6050, and Front Caps
    cuts.append(_box_at(MT3608_POS[0], MT3608_POS[1], -0.2, 8.0, 18.0, TRAY_FLOOR_THK + 0.4))
    cuts.append(_box_at(HUB_POS[0], HUB_POS[1], -0.2, 7.0, 14.0, TRAY_FLOOR_THK + 0.4))
    cuts.append(_box_at(MPU6050_POS[0], MPU6050_POS[1], -0.2, 12.0, 14.0, TRAY_FLOOR_THK + 0.4))
    cuts.append(_box_at(0.0, +20.5, -0.2, 7.0, 8.0, TRAY_FLOOR_THK + 0.4))

    # Dedicated wire pass-through slots:
    # - Rear XT30 battery pigtail slot (X=+6.6, Y=-33.6)
    cuts.append(_box_at(HUB_POS[0], -33.6, -0.2, 7.0, 2.4, TRAY_FLOOR_THK + 0.4))
    # - Side I2C/power slots beside MPU-6050
    for sx in (-1.0, 1.0):
        cuts.append(_box_at(sx * 10.6, MPU6050_POS[1], -0.2, 2.2, 12.0, TRAY_FLOOR_THK + 0.4))
    # - 4x corner motor-wire drop slots near pillars
    for px, py in (
        (-10.8, +16.5),
        (+10.8, +16.5),
        (+10.8, -28.0),
        (-10.8, -28.0),
    ):
        cuts.append(_box_at(px, py, -0.2, 2.6, 4.0, TRAY_FLOOR_THK + 0.4))

    base = floor_plate
    for c in cuts:
        base = base - c
    parts.append(base)

    # 2. Four corner mounting bosses + bridges to side rails (aligning with lower_frame pins)
    pin_r = 1.0 + FIT_CLEARANCE  # 1.25 mm radius (2.5 mm hole for 2.0 mm pin)
    boss_r = 2.1
    socket_holes = []
    for px, py in (
        (-LOWER_PILLAR_X, +LOWER_PILLAR_Y_FRONT),
        (+LOWER_PILLAR_X, +LOWER_PILLAR_Y_FRONT),
        (+LOWER_PILLAR_X, +LOWER_PILLAR_Y_REAR),
        (-LOWER_PILLAR_X, +LOWER_PILLAR_Y_REAR),
    ):
        parts.append(_cyl_at(px, py, 0.0, boss_r, 2.4))
        socket_holes.append(_cyl_at(px, py, -0.2, pin_r, 3.0))

    # 3. Component Retention Cradles (all <= 2.4 mm above floor so uncut ESP32 pins clear!)
    # 3a. Central spine rib separating MT3608 (-12.1..-0.1) & XT30 Hub (+1.1..+12.1)
    parts.append(_box_at(+0.5, -13.0, TRAY_FLOOR_THK, 0.9, 8.0, 1.8))
    parts.append(_box_at(+0.5, -29.0, TRAY_FLOOR_THK, 0.9, 7.0, 1.8))
    # Front stop bar between Rear Bay (ends at Y=-8.0) and MPU-6050 (starts at Y=-6.5)
    parts.append(_box_at(0.0, -7.25, TRAY_FLOOR_THK, 22.0, 1.0, 1.6))

    # 3b. MT3608 rear stop & outer guide (0.2 mm clear of MT3608; top Z=2.4 < 3.4 pin tips)
    parts.append(_box_at(MT3608_POS[0], -35.0, TRAY_FLOOR_THK, 8.0, 1.2, 1.8))
    parts.append(_box_at(-12.75, -21.0, TRAY_FLOOR_THK, 0.9, 12.0, 1.2))

    # 3c. XT30 + MOSFET Hub outer side guide (0.2 mm clear; top Z=2.4 < 3.4 pin tips)
    parts.append(_box_at(+12.75, -21.0, TRAY_FLOOR_THK, 0.9, 12.0, 1.2))

    # 3d. MPU-6050 GY-521 cradle at (0, +3.5): 4 corner L-stops
    mx, my = MPU6050_POS
    mw_half = MPU6050_WID * 0.5 + 0.25 + 0.6  # 9.35 mm
    ml_half = MPU6050_LEN * 0.5 + 0.25 + 0.6  # 10.85 mm
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            parts.append(_box_at(mx + sx * mw_half, my + sy * (ml_half - 2.0), TRAY_FLOOR_THK, 1.2, 4.0, 1.8))
            parts.append(_box_at(mx + sx * (mw_half - 2.0), my + sy * ml_half, TRAY_FLOOR_THK, 4.0, 1.2, 1.8))

    # 3e. Front 220uF Capacitor U-cradles (C1 right, C2 left)
    for cx, cy in (CAP_C1_POS, CAP_C2_POS):
        cr = CAP_DIA * 0.5 + 0.2
        for sx in (-1.0, 1.0):
            parts.append(_box_at(cx + sx * (cr + 0.6), cy, TRAY_FLOOR_THK, 1.2, CAP_LEN - 2.0, 2.8))

    # 4. Elevated 4-corner ESP32 DEVKIT V1 cradle towers (supports PCB at Z = ESP32_TRAY_Z = 9.2 mm)
    # Unified 45-deg corbelled XZ profile eliminates flat overhangs and thin steps.
    esp_x_in = ESP32_WID * 0.5 + FIT_CLEARANCE        # 14.50 mm (0.25 mm clear of 14.25 mm PCB)
    esp_x_out = esp_x_in + 2.0                        # 16.50 mm (2.0 mm thick tower column)
    shelf_x_in = ESP32_WID * 0.5 - 1.2                # 13.05 mm (supports 1.2 mm under PCB edge)
    shelf_drop = esp_x_in - shelf_x_in                # 1.45 mm -> 45-deg underside slope!
    esp_py_f = ESP32_CENTER_Y + ESP32_LEN * 0.5 + FIT_CLEARANCE + 1.6  # +26.10 mm
    esp_py_r = ESP32_CENTER_Y - ESP32_LEN * 0.5 - FIT_CLEARANCE - 1.6  # -29.10 mm
    tower_l = 3.2

    for sx in (-1.0, 1.0):
        for py, p_pillar_y in ((esp_py_f, LOWER_PILLAR_Y_FRONT), (esp_py_r, LOWER_PILLAR_Y_REAR)):
            # Bridge connecting tower base cleanly to tray edge & pillar boss
            parts.append(_box_at(sx * 15.0, py, 0.0, 3.4, tower_l, TRAY_FLOOR_THK))
            if abs(py - p_pillar_y) > 0.1:
                parts.append(
                    _box_at(
                        sx * 14.5,
                        (py + p_pillar_y) * 0.5,
                        0.0,
                        2.6,
                        abs(py - p_pillar_y) + 3.0,
                        TRAY_FLOOR_THK,
                    )
                )
            # Single clean XZ cross-section for tower + 45-deg corbelled shelf + top retainer
            z_corbel_start = ESP32_TRAY_Z - shelf_drop
            z_top = ESP32_TRAY_Z + 2.2
            pts_xz = [
                (sx * esp_x_in, 0.0),
                (sx * esp_x_out, 0.0),
                (sx * esp_x_out, z_top),
                (sx * esp_x_in, z_top),
                (sx * esp_x_in, ESP32_TRAY_Z),
                (sx * shelf_x_in, ESP32_TRAY_Z),
                (sx * esp_x_in, z_corbel_start),
            ]
            if sx < 0:
                pts_xz = list(reversed(pts_xz))
            xz_face = bd.Plane.XZ * bd.Face(bd.Polyline(*pts_xz, close=True))
            tower = bd.Pos(0.0, py - tower_l * 0.5, 0.0) * bd.extrude(xz_face, tower_l, dir=(0, 1, 0))
            parts.append(tower)

    tray = parts[0]
    for p in parts[1:]:
        tray = tray + p
    for hole in socket_holes:
        tray = tray - hole

    tray.label = "avionics_tray"
    _apply_frame_material(tray)
    return tray


@model
def drone_frame():
    """Complete assembled two-part plastic drone frame (PETG FDM, <= 15 g, <= 6 in diagonal)."""
    lower = lower_frame().shape
    tray_placed = bd.Pos(0.0, 0.0, TRAY_MOUNT_Z) * avionics_tray().shape

    total_mass_g = lower.mass() + tray_placed.mass()
    assert total_mass_g <= MAX_FRAME_MASS_GRAMS, (
        f"Plastic frame mass {total_mass_g:.2f} g exceeds {MAX_FRAME_MASS_GRAMS:.2f} g limit"
    )

    asm = bd.Compound(children=[lower, tray_placed], label="drone_frame")
    return asm


if __name__ == "__main__":
    lower_frame()
    avionics_tray()
    drone_frame()
