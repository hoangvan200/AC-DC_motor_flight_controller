"""
Full quadcopter assembly combining the 2-part plastic airframe with all
electronics, battery, 8520 motors, 75mm propellers, and routed wire harness.
"""

import build123d as bd
from cad import model

try:
    from .components import (
        create_battery,
        create_capacitors,
        create_esp32_devkit_v1,
        create_motors_and_props,
        create_mpu6050,
        create_mt3608,
        create_wire_harness,
        create_xt30_mosfet_hub,
    )
    from .frame import drone_frame
except ImportError:
    from components import (
        create_battery,
        create_capacitors,
        create_esp32_devkit_v1,
        create_motors_and_props,
        create_mpu6050,
        create_mt3608,
        create_wire_harness,
        create_xt30_mosfet_hub,
    )
    from frame import drone_frame


@model
def drone_assembly():
    """Complete Quad-8520 drone assembly for clearance, CoG, and wiring verification."""
    frame = drone_frame().shape
    battery = create_battery()
    mt3608 = create_mt3608()
    hub = create_xt30_mosfet_hub()
    mpu = create_mpu6050()
    caps = create_capacitors()
    esp32 = create_esp32_devkit_v1()
    motors = create_motors_and_props()
    harness = create_wire_harness()

    return bd.Compound(
        children=[frame, battery, mt3608, hub, mpu, caps, esp32, motors, harness],
        label="drone_assembly",
    )


if __name__ == "__main__":
    drone_assembly()
