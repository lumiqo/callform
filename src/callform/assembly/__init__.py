"""Rigid assembly SDK: component definition, descriptors and reference kinematics.

Geometry generation/export stays in user/backend code (no Blender dependency here).
A component build writes a GLB plus ``component.json`` (see ``Component.write``);
assemblies are authored as ``assembly.json`` (see docs/assembly.md).
"""
import json
import os

from ..frame import Frame
from .fk import (FKError, JOINT_DOFS, solve, to_gltf, pose, motion, joint_values,
                 frame_matrix, matrix_to_quaternion)
from .validate import (ASSEMBLY_SCHEMA, COMPONENT_SCHEMA, validate_assembly,
                       validate_component)

__all__ = ["Component", "component", "components", "clear_registry", "Frame", "FKError",
           "JOINT_DOFS", "solve", "to_gltf", "pose", "motion", "joint_values", "frame_matrix",
           "matrix_to_quaternion", "validate_assembly", "validate_component",
           "ASSEMBLY_SCHEMA", "COMPONENT_SCHEMA", "DESCRIPTOR_NAME"]

DESCRIPTOR_NAME = "component.json"
_REGISTRY = {}


class Component:
    """A component variant: an id, a variant name and named local port frames.

    Ports are frames in the component's own local coordinates (Callform conventions).
    """

    def __init__(self, id, variant="preview"):
        self.id, self.variant = id, variant
        self.ports = {}

    def port(self, name, position=(0, 0, 0), quaternion=None, *, euler_deg=None):
        """Declare a local port frame. Orientation: quaternion (x,y,z,w) or XYZ Euler degrees."""
        if name in self.ports:
            raise ValueError("duplicate port %r on component %r" % (name, self.id))
        if quaternion is not None and euler_deg is not None:
            raise ValueError("give quaternion or euler_deg, not both")
        if euler_deg is not None:
            fr = Frame.from_euler(position, euler_deg)
        else:
            fr = Frame(position, quaternion if quaternion is not None else (0, 0, 0, 1))
        self.ports[name] = fr
        return fr

    def to_dict(self, model):
        """component.json content; ``model`` is the GLB path relative to component.json."""
        return {"schema": COMPONENT_SCHEMA, "id": self.id, "variant": self.variant,
                "units": {"length": "m", "angle": "deg"}, "model": model,
                "ports": {n: {"position": list(f.position), "quaternion": list(f.quaternion)}
                          for n, f in self.ports.items()}}

    def write(self, output_dir, model, descriptor=DESCRIPTOR_NAME):
        """Write ``<output_dir>/<descriptor>`` (the GLB itself is written by the caller)."""
        os.makedirs(output_dir, exist_ok=True)
        path = os.path.join(output_dir, descriptor)
        with open(path, "w", encoding="utf-8") as f:
            f.write(json.dumps(self.to_dict(model), indent=2) + "\n")
        return path


def component(id, variant="preview"):
    """Create and register a component variant. (id, variant) must be unique per process."""
    key = (id, variant)
    if key in _REGISTRY:
        raise ValueError("component %r variant %r already registered" % key)
    _REGISTRY[key] = c = Component(id, variant)
    return c


def components():
    """Registered components, ``{(id, variant): Component}``."""
    return dict(_REGISTRY)


def clear_registry():
    _REGISTRY.clear()
