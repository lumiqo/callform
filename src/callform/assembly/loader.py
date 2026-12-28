"""Resolve descriptors relative to their own file, optionally under one root."""

import json
from pathlib import Path, PureWindowsPath

from . import validate as v
from .composition import SCHEMA


def check(issues):
    if issues:
        raise ValueError(str(issues))


def descriptor_path(path):
    path = Path(path).absolute()
    return path / "component.json" if path.is_dir() else path


def load(cls, path, root):
    path = descriptor_path(path)
    if root is not None:
        root = Path(root).resolve()
    active = set()
    cache = {}

    def resolve(base, name):
        if (
            not isinstance(name, str)
            or not name
            or "\\" in name
            or PureWindowsPath(name).anchor
        ):
            raise ValueError(f"invalid relative path {name!r}")
        p = (base / name).resolve()
        if root is not None and not p.is_relative_to(root):
            raise ValueError(f"outside project root: {p}")
        if not p.is_file():
            raise ValueError(f"missing file: {p}")
        return p

    def visit(p):
        if p in active:
            raise ValueError(f"component cycle: {p}")
        if p in cache:
            return cache[p]
        active.add(p)
        d = json.loads(p.read_text(encoding="utf8"))
        schema = d["schema"]
        legacy = schema == v.ASSEMBLY_SCHEMA
        if legacy:
            check(v.validate_assembly(d, p.parent, check_files=False))
            for ref in d["components"].values():
                resolve(p.parent, ref["model"])
                resolve(p.parent, ref["descriptor"])
            check(v.validate_assembly(d, p.parent))
            d["instances"][d["root"]]["transform"] = d.get("root_transform", {})
            d.update(id="assembly", ports={})
        else:
            check(v.validate_component(d))
        c = cls(d["id"], d.get("variant", "preview"), extras=d.get("extras"))
        c.path = p
        c._v2 = legacy or schema == SCHEMA
        if "model" in d:
            c.model = resolve(p.parent, d["model"])
        for n, f in d["ports"].items():
            if "source" in f:
                c.expose_port(n, f["source"])
            else:
                c.port(n, **f)
        for k, ref in d.get("components", {}).items():
            c.refs[k] = visit(resolve(p.parent, ref["descriptor"]))
        for name, t in (("instances", dict), ("joints", list), ("constraints", list)):
            if name in d:
                if not isinstance(d[name], t):
                    raise ValueError("invalid " + name)
                setattr(c, name, d[name])
        c._saved = c._state()
        active.remove(p)
        cache[p] = c
        return c

    try:
        c = visit(resolve(path.parent, path.name))
        c.validate()
        return c
    except (KeyError, TypeError, AttributeError, IndexError) as exc:
        raise ValueError(f"invalid descriptor {path}: {exc}") from exc
