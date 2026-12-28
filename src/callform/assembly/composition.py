"""Authoring API. Definitions are shared, pose overrides belong to an occurrence."""

import json
import os
from copy import deepcopy
from pathlib import Path

from ..frame import Frame
from . import validate as v
from .transform import Transform

SCHEMA = v.COMPOSITE_SCHEMA


def join(base, name):
    return base + "/" + name if base else name


class Instance:
    def __init__(self, path):
        self.path = path

    def instance(self, path):
        return Instance(join(self.path, path))

    def port(self, name):
        return dict(instance=self.path, port=name)


def endpoint(parent):
    if isinstance(parent, Instance):
        return dict(instance=parent.path)
    if isinstance(parent, str):
        return dict(instance=parent)
    return parent


class Composite:
    def __init__(self):
        self.refs = {}
        self.instances = {}
        self.joints = []
        self.constraints = []
        self.sources = {}
        self.path = self.model = None
        self._v2 = False
        self._saved = None
        self._counts = {}

    @classmethod
    def load(cls, path, *, root=None):
        from .loader import load

        return load(cls, path, root)

    def port_ref(self, name):
        return Instance("$self").port(name)

    def expose_port(self, name, source):
        if name in self.ports or name in self.sources:
            raise ValueError("duplicate port " + name)
        self.sources[name] = source

    def instance(self, path):
        return Instance(path)

    def _add(self, c, id, values):
        if not isinstance(c, Composite):
            from .loader import descriptor_path

            path = descriptor_path(c).resolve()
            c = next((r for r in self.refs.values() if r.path == path), None)
            if c is None:
                c = self.load(path)
        key = c.id
        i = 1
        while key in self.refs and self.refs[key] is not c:
            i += 1
            key = f"{c.id}_{i}"
        if id is None:
            n = self._counts.get(key, 0) + 1
            while f"{key}_{n}" in self.instances:
                n += 1
            self._counts[key] = n
            id = f"{key}_{n}"
        if not v.ID_RE.fullmatch(id) or id in self.instances:
            raise ValueError("invalid or duplicate instance " + id)
        self.refs[key] = c
        self.instances[id] = dict(component=key)
        if values is not None:
            self.instances[id]["joint_values"] = deepcopy(values)
        return Instance(id)

    def place(
        self,
        c,
        *,
        id=None,
        parent=None,
        position=(0, 0, 0),
        yaw=None,
        euler_deg=None,
        quaternion=None,
        scale=1,
        inherit_scale=True,
        anchor=None,
        joint_values=None,
    ):
        if sum(a is not None for a in (yaw, euler_deg, quaternion)) > 1:
            raise ValueError("choose one rotation")
        if yaw is not None:
            euler_deg = (0, 0, yaw)
        if euler_deg is not None:
            quaternion = Frame.from_euler(position, euler_deg).quaternion
        t = Transform(
            position, quaternion if quaternion is not None else (0, 0, 0, 1), scale
        )
        inst = self._add(c, id, joint_values)
        d = self.instances[inst.path]
        d["transform"] = t.to_dict()
        if parent is not None:
            d["parent"] = endpoint(parent)
        if anchor is not None:
            d["anchor"] = anchor
        if inherit_scale is not True:
            d["inherit_scale"] = inherit_scale
        return inst

    def attach(
        self,
        c,
        *,
        parent="$self",
        child=None,
        id=None,
        joint="fixed",
        joint_id=None,
        joint_values=None,
        **options,
    ):
        inst = self._add(c, id, joint_values)
        ep = inst.port(child) if child is not None else endpoint(inst)
        self.joints.append(
            dict(
                id=joint_id or inst.path,
                type=joint,
                parent=endpoint(parent),
                child=ep,
                **deepcopy(options),
            )
        )
        return inst

    def to_dict(self, model=None, *, directory=None):
        base = Path(directory or (self.path.parent if self.path else ".")).resolve()

        def rel(path):
            return Path(os.path.relpath(path, base)).as_posix()

        if model is None and self.model:
            model = rel(self.model)
        doc = self._leaf(str(model) if model is not None else None)
        if model is None:
            del doc["model"]
        if (
            self._v2
            or self.refs
            or self.sources
            or self.instances
            or self.joints
            or self.constraints
            or model is None
            or not v._relpath_ok(str(model))
        ):
            doc.update(
                schema=SCHEMA,
                components={},
                instances=self.instances,
                joints=self.joints,
                constraints=self.constraints,
            )
            for key, c in self.refs.items():
                if not c.path:
                    raise ValueError(f"write child {key} before its parent")
                doc["components"][key] = dict(descriptor=rel(c.path))
            doc["ports"].update({k: dict(source=s) for k, s in self.sources.items()})
        return doc

    def _state(self):
        """Canonical descriptor content at the saved location."""
        return json.dumps(self.to_dict(directory=self.path.parent), sort_keys=True)

    def _descendants(self):
        found = {}
        stack = list(self.refs.values())
        while stack:
            c = stack.pop()
            if id(c) not in found:
                found[id(c)] = c
                stack.extend(c.refs.values())
        return found.values()

    def check_saved(self):
        """Raise unless every descendant definition matches its descriptor on disk."""
        descendants = self._descendants()
        for c in descendants:
            if not c.path:
                raise ValueError(f"write child {c.id} before its parent")
        for c in descendants:
            if c._state() != c._saved:
                raise ValueError(f"child {c.id} changed after it was written: {c.path}")

    def write(self, output_dir, model=None, descriptor="component.json"):
        path = (Path(output_dir) / descriptor).absolute()
        doc = self.to_dict(model, directory=path.parent)
        if doc["schema"] == SCHEMA:
            issues = v.validate_component(doc)
            if issues:
                raise ValueError(str(issues))
            self.validate()
            self.check_saved()
            if any(c.path == path.resolve() for c in self._descendants()):
                raise ValueError("cannot overwrite descendant descriptor")
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(
            json.dumps(doc, indent=2, allow_nan=False) + "\n", encoding="utf8"
        )
        self.path = path.resolve()
        if model is not None:
            self.model = (path.parent / model).resolve()
        self._saved = self._state()
        return os.path.join(output_dir, descriptor)

    def pose(self):
        return Pose(self)

    def validate(self):
        self.pose().evaluate()

    def export(self, path):
        return self.pose().export(path)

    def world_transform(self, path=""):
        return self.pose().world_transform(path)

    def world_port(self, name, path=""):
        return self.pose().world_port(name, path)


class Pose:
    def __init__(self, component):
        self.component = component
        self.values = {}

    def evaluate(self):
        from .evaluate import Evaluation

        return Evaluation(self.component, self.values)

    def set_joint(self, path, **values):
        self.values.setdefault(path, {}).update(values)
        return self

    def apply(self):
        graph = self.evaluate()
        for path, values in self.values.items():
            first, sep, rest = path.partition("/")
            target = (
                self.component.instances[first]
                .setdefault("joint_values", {})
                .setdefault(rest, {})
                if sep
                else graph.joints[first].setdefault("initial", {})
            )
            target.update(values)
        self.values.clear()

    def world_transform(self, path=""):
        return self.evaluate().world[path]

    def world_port(self, name, path=""):
        return self.evaluate().port(path, name)

    def export(self, path):
        return self.evaluate().export(path)
