"""
CAD 3D Model: Breadboard Wiring Assembly (AOD403 D403 MOSFET Update)
ESP32-C3 SuperMini + TP4056 + 14500 Battery + AOD403 (D403) P-MOSFET + Coreless 8520 Motor

Official ESP32-C3 SuperMini Pinout:
- Right Row (Top to Bottom, USB-C at Top):
  1: 5V   2: GND   3: 3V3   4: GPIO4 (PWM)   5: GPIO3   6: GPIO2   7: GPIO1   8: GPIO0
- Left Row (Top to Bottom, USB-C at Top):
  1: GPIO5   2: GPIO6   3: GPIO7   4: GPIO8   5: GPIO9   6: GPIO10  7: GPIO20  8: GPIO21

AOD403 (D403) Pinout (TO-252 / TO-251):
- Pin 1 (Left): Gate [ G ]
- Pin 2 (Center / Tab): Drain [ D ]
- Pin 3 (Right): Source [ S ]
"""

import build123d as bd
from cad import glb


def create_breadboard():
    # Standard Half-Size Breadboard (84mm x 55mm x 9mm)
    base = bd.Box(84, 55, 9)
    base.label = "breadboard_base"
    base.color = "#f8fafc"

    # Center trough dividing left and right terminal banks
    trough = bd.Box(84, 4, 3)
    trough = bd.Pos(0, 0, 4.5) * trough
    bb = base - trough

    # Power rail stripes (Red = + / Blue = -)
    red_rail_top = bd.Box(80, 1.5, 0.4)
    red_rail_top = bd.Pos(0, 24, 4.6) * red_rail_top
    red_rail_top.label = "red_rail_top"
    red_rail_top.color = "#ef4444"

    blue_rail_top = bd.Box(80, 1.5, 0.4)
    blue_rail_top = bd.Pos(0, 21, 4.6) * blue_rail_top
    blue_rail_top.label = "blue_rail_top"
    blue_rail_top.color = "#3b82f6"

    red_rail_bot = bd.Box(80, 1.5, 0.4)
    red_rail_bot = bd.Pos(0, -21, 4.6) * red_rail_bot
    red_rail_bot.label = "red_rail_bot"
    red_rail_bot.color = "#ef4444"

    blue_rail_bot = bd.Box(80, 1.5, 0.4)
    blue_rail_bot = bd.Pos(0, -24, 4.6) * blue_rail_bot
    blue_rail_bot.label = "blue_rail_bot"
    blue_rail_bot.color = "#3b82f6"

    return bd.Compound(children=[bb, red_rail_top, blue_rail_top, red_rail_bot, blue_rail_bot])


def create_esp32_c3_supermini():
    # ESP32-C3 SuperMini PCB (22.5mm x 18mm x 1.6mm)
    pcb = bd.Box(22.5, 18.0, 1.6)
    pcb.label = "esp32_c3_pcb"
    pcb.color = "#0f172a"  # Matte black PCB

    # USB-C Connector (metal shield 9mm x 7.5mm x 3.2mm at Top Edge: -X)
    usbc = bd.Box(9.0, 7.5, 3.2)
    usbc = bd.Pos(-8.5, 0, 2.4) * usbc
    usbc.label = "usbc_port"
    usbc.color = "#cbd5e1"  # Nickel metal

    # Tactile Buttons: BOOT (Left / +Y) and RST (Right / -Y)
    btn_boot_body = bd.Box(3.0, 3.0, 1.5)
    btn_boot_body = bd.Pos(-2.5, 3.5, 1.5) * btn_boot_body
    btn_boot_body.color = "#cbd5e1"
    btn_boot_act = bd.Cylinder(0.9, 0.8)
    btn_boot_act = bd.Pos(-2.5, 3.5, 2.6) * btn_boot_act
    btn_boot_act.color = "#020617"

    btn_rst_body = bd.Box(3.0, 3.0, 1.5)
    btn_rst_body = bd.Pos(-2.5, -3.5, 1.5) * btn_rst_body
    btn_rst_body.color = "#cbd5e1"
    btn_rst_act = bd.Cylinder(0.9, 0.8)
    btn_rst_act = bd.Pos(-2.5, -3.5, 2.6) * btn_rst_act
    btn_rst_act.color = "#020617"

    # ESP32-C3 QFN SoC (4mm x 4mm x 0.9mm) rotated 45 deg diamond style as on actual board
    rot_soc = bd.Rotation(0, 0, 45)
    soc = rot_soc * bd.Box(4.0, 4.0, 0.9)
    soc = bd.Pos(3.0, 0, 1.25) * soc
    soc.label = "esp32_c3_soc"
    soc.color = "#1e293b"

    # Ceramic Antenna / Chip at bottom (+X edge)
    ant = bd.Box(3.0, 5.0, 1.2)
    ant = bd.Pos(9.0, 0, 1.4) * ant
    ant.label = "ceramic_antenna"
    ant.color = "#ef4444"  # Red/white ceramic antenna as in photo

    # Header pins underneath (Gold plated 2.54mm headers)
    # Left row (GPIO5..21): Y = +7.5
    pins_left = bd.Box(19.0, 2.0, 4.5)
    pins_left = bd.Pos(-1.0, 7.5, -2.5) * pins_left
    pins_left.label = "pins_gpio5_to_21"
    pins_left.color = "#eab308"

    # Right row (5V, GND, 3V3, GPIO4..0): Y = -7.5
    pins_right = bd.Box(19.0, 2.0, 4.5)
    pins_right = bd.Pos(-1.0, -7.5, -2.5) * pins_right
    pins_right.label = "pins_power_and_gpio4_to_0"
    pins_right.color = "#eab308"

    # Key pin indicator dots on PCB:
    # 5V pad (Top Right): X = -8.0, Y = -7.5
    dot_5v = bd.Cylinder(0.7, 0.2)
    dot_5v = bd.Pos(-8.0, -7.5, 0.9) * dot_5v
    dot_5v.label = "pad_5v"
    dot_5v.color = "#ef4444"

    # GND pad (Right, pin 2): X = -5.46, Y = -7.5
    dot_gnd = bd.Cylinder(0.7, 0.2)
    dot_gnd = bd.Pos(-5.46, -7.5, 0.9) * dot_gnd
    dot_gnd.label = "pad_gnd"
    dot_gnd.color = "#020617"

    # 3V3 pad (Right, pin 3): X = -2.92, Y = -7.5
    dot_3v3 = bd.Cylinder(0.7, 0.2)
    dot_3v3 = bd.Pos(-2.92, -7.5, 0.9) * dot_3v3
    dot_3v3.label = "pad_3v3"
    dot_3v3.color = "#f97316"

    # GPIO4 pad (Right, pin 4 - PWM Motor): X = -0.38, Y = -7.5
    dot_gpio4 = bd.Cylinder(0.7, 0.2)
    dot_gpio4 = bd.Pos(-0.38, -7.5, 0.9) * dot_gpio4
    dot_gpio4.label = "pad_gpio4_pwm"
    dot_gpio4.color = "#eab308"

    module = bd.Compound(children=[
        pcb, usbc, btn_boot_body, btn_boot_act, btn_rst_body, btn_rst_act,
        soc, ant, pins_left, pins_right, dot_5v, dot_gnd, dot_3v3, dot_gpio4
    ])
    # Place straddling center trough on left half of breadboard
    return bd.Pos(-24, 0, 8.5) * module


def create_tp4056():
    # TP4056 Module PCB (28mm x 17mm x 1.5mm)
    pcb = bd.Box(28.0, 17.0, 1.5)
    pcb.label = "tp4056_pcb"
    pcb.color = "#2563eb"  # Characteristic Blue PCB

    # USB-C input port
    port = bd.Box(9.0, 7.5, 3.2)
    port = bd.Pos(-11.5, 0, 2.3) * port
    port.label = "tp4056_usbc"
    port.color = "#cbd5e1"

    # TP4056 IC + DW01A Protection IC
    ic1 = bd.Box(5.0, 4.0, 1.0)
    ic1 = bd.Pos(0, 0, 1.25) * ic1
    ic1.label = "tp4056_ic"
    ic1.color = "#090d16"

    ic2 = bd.Box(3.0, 3.0, 0.9)
    ic2 = bd.Pos(8.0, -3.0, 1.2) * ic2
    ic2.label = "dw01_protection_ic"
    ic2.color = "#090d16"

    module = bd.Compound(children=[pcb, port, ic1, ic2])
    return bd.Pos(62, -18, 0.75) * module


def create_battery_14500():
    # 14500 Li-ion Battery (Diameter 14mm, Length 50mm)
    rot = bd.Rotation(0, 90, 0)
    body = bd.Cylinder(7.0, 50.0)
    body = rot * body
    body.label = "battery_14500_cell"
    body.color = "#22c55e"  # Industrial Green PVC wrap

    # Positive button terminal
    pos_nub = bd.Cylinder(3.0, 2.0)
    pos_nub = bd.Pos(26.0, 0, 0) * (rot * pos_nub)
    pos_nub.label = "battery_pos_terminal"
    pos_nub.color = "#e2e8f0"

    # Negative flat terminal
    neg_nub = bd.Cylinder(6.0, 1.0)
    neg_nub = bd.Pos(-25.5, 0, 0) * (rot * neg_nub)
    neg_nub.label = "battery_neg_terminal"
    neg_nub.color = "#94a3b8"

    bat = bd.Compound(children=[body, pos_nub, neg_nub])
    return bd.Pos(62, 18, 7.0) * bat


def create_aod403_mosfet():
    # AOD403 (D403) 30V 70A Power MOSFET in TO-252 DPAK package (6.5mm x 6.0mm x 2.3mm)
    body = bd.Box(6.5, 6.0, 2.3)
    body.label = "aod403_dpak_body"
    body.color = "#18181b"  # Matte black epoxy

    # Exposed metal cooling tab on top/back (Drain)
    tab = bd.Box(5.4, 3.2, 0.6)
    tab = bd.Pos(0, 3.2, 0.4) * tab
    tab.label = "aod403_drain_tab"
    tab.color = "#cbd5e1"  # Nickel plated copper

    # Pin 1: Gate [ G ] (Left lead)
    p1 = bd.Box(0.8, 3.5, 0.4)
    p1 = bd.Pos(-2.54, -3.5, -0.6) * p1
    p1.color = "#cbd5e1"
    leg1 = bd.Cylinder(0.35, 5.0)
    leg1 = bd.Pos(-2.54, -4.5, -3.0) * leg1
    leg1.label = "pin_1_G_gate"
    leg1.color = "#cbd5e1"

    # Pin 2: Drain [ D ] (Center lead / Tab)
    p2 = bd.Box(0.8, 3.5, 0.4)
    p2 = bd.Pos(0, -3.5, -0.6) * p2
    p2.color = "#cbd5e1"
    leg2 = bd.Cylinder(0.35, 5.0)
    leg2 = bd.Pos(0, -4.5, -3.0) * leg2
    leg2.label = "pin_2_D_drain"
    leg2.color = "#cbd5e1"

    # Pin 3: Source [ S ] (Right lead)
    p3 = bd.Box(0.8, 3.5, 0.4)
    p3 = bd.Pos(2.54, -3.5, -0.6) * p3
    p3.color = "#cbd5e1"
    leg3 = bd.Cylinder(0.35, 5.0)
    leg3 = bd.Pos(2.54, -4.5, -3.0) * leg3
    leg3.label = "pin_3_S_source"
    leg3.color = "#cbd5e1"

    pkg = bd.Compound(children=[body, tab, p1, p2, p3, leg1, leg2, leg3])
    # Place on breadboard: pins plug into Y = 10.0 (Row 12: G, Row 13: D, Row 14: S)
    return bd.Pos(8, 14.5, 7.5) * pkg


def create_resistor_10k():
    # 10k Resistor (Cylinder 8mm long x 3.2mm dia)
    rot = bd.Rotation(0, 90, 0)
    body = bd.Cylinder(1.6, 8.0)
    body = rot * body
    body.label = "resistor_10k_body"
    body.color = "#60a5fa"  # Blue 1% metal film body

    lead1 = bd.Cylinder(0.3, 8.0)
    lead1 = bd.Pos(-6.0, 0, 0) * (rot * lead1)
    lead1.color = "#cbd5e1"

    lead2 = bd.Cylinder(0.3, 8.0)
    lead2 = bd.Pos(6.0, 0, 0) * (rot * lead2)
    lead2.color = "#cbd5e1"

    res = bd.Compound(children=[body, lead1, lead2])
    return bd.Pos(8, 16, 7.5) * res


def create_diode_1n4148():
    # 1N4148 High-Speed Glass Diode (Cylinder 4mm long x 2mm dia)
    rot = bd.Rotation(0, 90, 0)
    body = bd.Cylinder(1.0, 4.0)
    body = rot * body
    body.label = "diode_1n4148_body"
    body.color = "#ea580c"  # Orange glass body

    # Black cathode ring
    ring = bd.Cylinder(1.05, 0.8)
    ring = bd.Pos(1.2, 0, 0) * (rot * ring)
    ring.label = "diode_cathode_band"
    ring.color = "#020617"  # Black ring indicating Cathode (-)

    lead1 = bd.Cylinder(0.25, 7.0)
    lead1 = bd.Pos(-4.5, 0, 0) * (rot * lead1)
    lead1.color = "#cbd5e1"

    lead2 = bd.Cylinder(0.25, 7.0)
    lead2 = bd.Pos(4.5, 0, 0) * (rot * lead2)
    lead2.color = "#cbd5e1"

    dio = bd.Compound(children=[body, ring, lead1, lead2])
    return bd.Pos(20, 10, 7.5) * dio


def create_capacitor_220uf():
    # 220uF 10V Electrolytic Buffer Capacitor (Dia 6.3mm, Height 7.7mm)
    body = bd.Cylinder(3.15, 7.7)
    body.label = "cap_220uf_can"
    body.color = "#1e293b"  # Matte dark gray aluminum sleeve

    stripe = bd.Box(1.5, 6.3, 7.7)
    stripe = bd.Pos(-2.4, 0, 0) * stripe
    stripe.label = "cap_negative_stripe"
    stripe.color = "#cbd5e1"  # Silver cathode mark

    cap = bd.Compound(children=[body, stripe])
    # Place on bottom power rail
    return bd.Pos(-12, -22.5, 8.5) * cap


def create_motor_8520():
    # Coreless 8520 Motor (Diameter 8.5mm, Length 20mm)
    rot = bd.Rotation(90, 0, 0)
    can = bd.Cylinder(4.25, 20.0)
    can = rot * can
    can.label = "motor_8520_can"
    can.color = "#94a3b8"  # Brushed stainless steel can

    cap = bd.Cylinder(4.2, 2.0)
    cap = bd.Pos(0, -10.5, 0) * (rot * cap)
    cap.label = "motor_end_cap"
    cap.color = "#020617"

    shaft = bd.Cylinder(0.5, 5.0)
    shaft = bd.Pos(0, 12.5, 0) * (rot * shaft)
    shaft.label = "motor_shaft"
    shaft.color = "#cbd5e1"

    # Red Propeller Hub & Blades (55mm length)
    hub = bd.Cylinder(2.5, 5.0)
    hub = bd.Pos(0, 14.0, 0) * (rot * hub)
    hub.label = "propeller_hub"
    hub.color = "#dc2626"

    blade1 = bd.Box(25.0, 4.0, 0.8)
    blade1 = bd.Pos(13.0, 14.0, 0) * blade1
    blade1.label = "propeller_blade1"
    blade1.color = "#dc2626"

    blade2 = bd.Box(25.0, 4.0, 0.8)
    blade2 = bd.Pos(-13.0, 14.0, 0) * blade2
    blade2.label = "propeller_blade2"
    blade2.color = "#dc2626"

    motor = bd.Compound(children=[can, cap, shaft, hub, blade1, blade2])
    return bd.Pos(24, 38, 12.0) * motor


def create_jumper_wires():
    # Official Pinout Layout:
    # 5V pin is at (X = -32.0, Y = -7.5)
    # GND pin is at (X = -29.5, Y = -7.5)
    # GPIO4 (PWM) is at (X = -24.4, Y = -7.5)

    # 1. Yellow Wire: ESP32-C3 GPIO 4 (Pin 4 on Right row) to SI2301 Gate [ G ]
    # Originate at (X = -24.4, Y = -7.5), go to trough at Y = 0.0, route horizontally to X = 5.5, then to Gate at Y = 10.0
    w_yellow_seg1 = bd.Box(1.2, 7.5, 1.2)
    w_yellow_seg1 = bd.Pos(-24.4, -3.75, 8.0) * w_yellow_seg1

    w_yellow_seg2 = bd.Box(30.0, 1.2, 1.2)
    w_yellow_seg2 = bd.Pos(-9.45, 0.0, 8.0) * w_yellow_seg2

    w_yellow_seg3 = bd.Box(1.2, 10.0, 1.2)
    w_yellow_seg3 = bd.Pos(5.5, 5.0, 8.0) * w_yellow_seg3

    w_yellow = bd.Compound(children=[w_yellow_seg1, w_yellow_seg2, w_yellow_seg3])
    w_yellow.label = "gpio4_signal_wire"
    w_yellow.color = "#eab308"

    # 2. Red Wire 1: Power (+ rail) to ESP32-C3 5V pin (Pin 1 on Right row)
    w_red1 = bd.Box(1.2, 12.0, 1.2)
    w_red1 = bd.Pos(-32.0, -15.0, 8.5) * w_red1
    w_red1.label = "vcc_esp32_wire"
    w_red1.color = "#ef4444"

    # Red Wire 2: Power (+ rail) to AOD403 MOSFET Source [ S ] (Pin 3 at X=10.54)
    w_red2 = bd.Box(1.2, 12.0, 1.2)
    w_red2 = bd.Pos(10.54, 16.0, 8.5) * w_red2
    w_red2.label = "vcc_mosfet_wire"
    w_red2.color = "#ef4444"

    # 3. Black Wire: Ground (- rail) to ESP32-C3 GND pin (Pin 2 on Right row)
    w_black1 = bd.Box(1.2, 15.0, 1.2)
    w_black1 = bd.Pos(-29.5, -16.5, 8.5) * w_black1
    w_black1.label = "gnd_esp32_wire"
    w_black1.color = "#1e293b"

    # 4. Rail Bridge Jumpers (Connecting Bottom Rails to Top Rails)
    bridge_red = bd.Box(1.2, 45.0, 1.2)
    bridge_red = bd.Pos(-38.0, 1.5, 6.0) * bridge_red
    bridge_red.label = "power_rail_bridge_red"
    bridge_red.color = "#ef4444"

    bridge_blue = bd.Box(1.2, 45.0, 1.2)
    bridge_blue = bd.Pos(-40.0, -1.5, 5.5) * bridge_blue
    bridge_blue.label = "power_rail_bridge_blue"
    bridge_blue.color = "#2563eb"

    # 5. Motor Lead Wires
    # White wire (+) from Motor End (24, 28, 12) to Diode Cathode / MOSFET Drain [ D ] (8.0, 10, 7.5)
    m_white_seg1 = bd.Box(1.2, 10.0, 1.2)
    m_white_seg1 = bd.Pos(23.0, 23.0, 10.0) * m_white_seg1
    m_white_seg2 = bd.Box(15.0, 1.2, 1.2)
    m_white_seg2 = bd.Pos(15.5, 18.0, 8.5) * m_white_seg2
    m_white_seg3 = bd.Box(1.2, 8.0, 1.2)
    m_white_seg3 = bd.Pos(8.0, 14.0, 8.0) * m_white_seg3
    w_motor_pos = bd.Compound(children=[m_white_seg1, m_white_seg2, m_white_seg3])
    w_motor_pos.label = "motor_wire_pos"
    w_motor_pos.color = "#f8fafc"  # White wire (+)

    # Black wire (-) from Motor End (24, 28, 12) to Top Blue Ground Rail (25, 21, 5)
    w_motor_neg = bd.Box(1.2, 7.0, 1.2)
    w_motor_neg = bd.Pos(25.0, 24.5, 9.0) * w_motor_neg
    w_motor_neg.label = "motor_wire_neg"
    w_motor_neg.color = "#020617"  # Black wire (-)

    # 6. Battery to TP4056 leads
    bat_pos_wire = bd.Box(20.0, 1.5, 1.5)
    bat_pos_wire = bd.Pos(62.0, 0, 7.0) * bat_pos_wire
    bat_pos_wire.label = "bat_lead_pos"
    bat_pos_wire.color = "#ef4444"

    bat_neg_wire = bd.Box(20.0, 1.5, 1.5)
    bat_neg_wire = bd.Pos(62.0, 3, 6.0) * bat_neg_wire
    bat_neg_wire.label = "bat_lead_neg"
    bat_neg_wire.color = "#2563eb"

    # 7. TP4056 Output to Breadboard Rails
    tp_out_pos = bd.Box(22.0, 1.5, 1.5)
    tp_out_pos = bd.Pos(42.0, -21.0, 5.0) * tp_out_pos
    tp_out_pos.label = "tp_out_pos_rail"
    tp_out_pos.color = "#ef4444"

    tp_out_neg = bd.Box(22.0, 1.5, 1.5)
    tp_out_neg = bd.Pos(42.0, -24.0, 5.0) * tp_out_neg
    tp_out_neg.label = "tp_out_neg_rail"
    tp_out_neg.color = "#2563eb"

    return bd.Compound(children=[
        w_yellow, w_red1, w_red2, w_black1,
        bridge_red, bridge_blue, w_motor_pos, w_motor_neg,
        bat_pos_wire, bat_neg_wire, tp_out_pos, tp_out_neg
    ])


@glb("breadboard_assembly.glb")
def breadboard_assembly():
    bb = create_breadboard()
    esp32 = create_esp32_c3_supermini()
    tp4056 = create_tp4056()
    bat = create_battery_14500()
    cap = create_capacitor_220uf()
    mosfet = create_aod403_mosfet()
    res = create_resistor_10k()
    dio = create_diode_1n4148()
    motor = create_motor_8520()
    wires = create_jumper_wires()

    return bd.Compound(children=[
        bb, esp32, tp4056, bat, cap, mosfet, res, dio, motor, wires
    ])


if __name__ == "__main__":
    breadboard_assembly()
