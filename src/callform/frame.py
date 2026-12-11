"""Coordinate frame: origin + orientation quaternion (x, y, z, w).

Conventions: right-handed, Z up, +X forward, units are metres, angles in the
public API are degrees unless stated. A frame's local axes are the columns of
its rotation matrix; ports and joints are expressed in the *owning part's*
local frame.
"""
import math


def _norm(q):
    n = math.sqrt(sum(c * c for c in q))
    if n == 0:
        raise ValueError("zero-length quaternion")
    return tuple(c / n for c in q)


class Frame:
    __slots__ = ("position", "quaternion")

    def __init__(self, position=(0.0, 0.0, 0.0), quaternion=(0.0, 0.0, 0.0, 1.0)):
        if len(position) != 3:
            raise ValueError("position must have 3 components")
        if len(quaternion) != 4:
            raise ValueError("quaternion must have 4 components (x, y, z, w)")
        self.position = tuple(float(c) for c in position)
        self.quaternion = _norm(tuple(float(c) for c in quaternion))

    @classmethod
    def from_euler(cls, position=(0, 0, 0), euler_deg=(0, 0, 0)):
        """Intrinsic-free XYZ Euler angles in degrees (rotate X, then Y, then Z, about fixed axes)."""
        return cls(position, euler_to_quaternion(euler_deg))

    @classmethod
    def coerce(cls, value):
        """Accept a Frame, a position (3), a (position, orientation) pair, or a dict."""
        if isinstance(value, Frame):
            return value
        if isinstance(value, dict):
            return cls(value.get("position", (0, 0, 0)), value.get("quaternion", (0, 0, 0, 1)))
        return cls(value)

    def matrix(self):
        x, y, z, w = self.quaternion
        r = ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
             (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
             (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))
        p = self.position
        return [list(r[i]) + [p[i]] for i in range(3)] + [[0.0, 0.0, 0.0, 1.0]]

    def axes(self):
        m = self.matrix()
        return {"x": [m[i][0] for i in range(3)], "y": [m[i][1] for i in range(3)],
                "z": [m[i][2] for i in range(3)]}

    def to_dict(self):
        return {"position": list(self.position), "quaternion": list(self.quaternion),
                "axes": self.axes()}

    def __repr__(self):
        return f"Frame(position={self.position}, quaternion={self.quaternion})"


def euler_to_quaternion(euler_deg):
    ax, ay, az = (math.radians(a) / 2 for a in euler_deg)
    cx, sx, cy, sy, cz, sz = math.cos(ax), math.sin(ax), math.cos(ay), math.sin(ay), math.cos(az), math.sin(az)
    # R = Rz * Ry * Rx
    return (sx * cy * cz - cx * sy * sz, cx * sy * cz + sx * cy * sz,
            cx * cy * sz - sx * sy * cz, cx * cy * cz + sx * sy * sz)
