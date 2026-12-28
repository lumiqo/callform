"""Positive uniform similarities in Callform coordinates."""

from dataclasses import dataclass
from math import hypot, isclose

from ..frame import Frame
from . import fk
from .validate import _num


@dataclass(frozen=True)
class Transform:
    position: tuple = (0, 0, 0)
    rotation: tuple = (0, 0, 0, 1)
    scale: float = 1.0

    def __post_init__(self):
        if (
            not _num(self.scale)
            or self.scale <= 0
            or not all(_num(v) for v in (*self.position, *self.rotation))
        ):
            raise ValueError("expected finite transform and positive uniform scale")
        f = Frame(self.position, self.rotation)
        object.__setattr__(self, "position", f.position)
        object.__setattr__(self, "rotation", f.quaternion)

    @classmethod
    def read(cls, d):
        return cls(
            d.get("position", (0, 0, 0)),
            d.get("quaternion", (0, 0, 0, 1)),
            d.get("scale", 1),
        )

    def to_dict(self):
        return dict(
            position=list(self.position),
            quaternion=list(self.rotation),
            scale=self.scale,
        )

    def rigid(self):
        return Frame(self.position, self.rotation).matrix()

    def to_matrix(self):
        m = self.rigid()
        for row in m[:3]:
            row[:3] = [x * self.scale for x in row[:3]]
        return m

    @classmethod
    def from_matrix(cls, m):
        s = hypot(*m[0][:3])
        if not s or list(m[3]) != [0, 0, 0, 1]:
            raise ValueError("invalid similarity")
        r = [[x / s for x in row[:3]] for row in m[:3]]
        t = cls(tuple(row[3] for row in m[:3]), fk.matrix_to_quaternion(r), s)
        if any(
            not isclose(a, b, abs_tol=1e-9)
            for row, ref in zip(r, t.rigid())
            for a, b in zip(row, ref)
        ):
            raise ValueError("expected a rotation and positive uniform scale")
        return t

    def transform_vector(self, v):
        return tuple(
            self.scale * sum(a * b for a, b in zip(row[:3], v))
            for row in self.rigid()[:3]
        )

    def transform_point(self, v):
        return tuple(a + b for a, b in zip(self.position, self.transform_vector(v)))

    def compose(self, b):
        x, y, z, w = self.rotation
        i, j, k, l = b.rotation
        return Transform(
            self.transform_point(b.position),
            (
                w * i + x * l + y * k - z * j,
                w * j + y * l + z * i - x * k,
                w * k + z * l + x * j - y * i,
                w * l - x * i - y * j - z * k,
            ),
            self.scale * b.scale,
        )

    def inverse(self):
        x, y, z, w = self.rotation
        inv = Transform(rotation=(-x, -y, -z, w), scale=1 / self.scale)
        return Transform(
            inv.transform_vector(tuple(-p for p in self.position)),
            inv.rotation,
            inv.scale,
        )
