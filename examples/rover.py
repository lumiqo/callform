"""Rover-like example: six wheels, per-wheel overrides, replacement, ports, joints."""
import callform
from callform import part, param, port, joint, output


@part(kind="wheel")
def wheel(radius_default=0.15):
    radius = param("radius", radius_default, "float", min=0.01, unit="m")
    width = param("width", 0.1, "float", unit="m")
    param("color", "#333333", "color")
    port("hub", (0, 0, 0), euler_deg=(90, 0, 0))   # axle along local Y
    output("bounds", {"r": radius, "w": width}, semantic="bounding_cylinder")
    return radius


@part(kind="wheel")
def spiked_wheel(radius_default=0.15):
    radius = param("radius", radius_default, "float", min=0.01)
    param("spikes", 12, "int", min=0)
    port("hub", (0, 0, 0), euler_deg=(90, 0, 0))
    return radius


@part(kind="wheel")
def sensor_wheel(radius_default, encoder):  # needs an extra arg: not a candidate
    return radius_default


@part
def chassis():
    length = param("length", 1.2, "float", unit="m")
    width = param("width", 0.8, "float", unit="m")
    for side, sy in (("left", 1), ("right", -1)):
        for i, x in enumerate((0.5, 0.0, -0.5)):
            port(f"mount_{side}_{i}", (x * length / 1.2, sy * width / 2, -0.05))
    return length


@part
def rover():
    ch = "rover[0]/chassis[0]"; c = chassis()
    for side in ("left", "right"):
        for i in range(3):
            w = wheel(_id=f"{side}{i}"); w_path = f"rover[0]/wheel#{side}{i}"
            joint(f"drive_{side}_{i}", "revolute", f"mount_{side}_{i}", "hub", axis=(0, 1, 0),
                  damping=0.1, parent=ch, child=w_path)
    return c
