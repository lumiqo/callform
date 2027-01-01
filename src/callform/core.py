"""Core of Callform: part decorator, call-tree recording, params, ports, joints."""
import contextvars
import re
import functools
import inspect
import json
import math
import os
import random

from .frame import Frame, euler_to_quaternion

PARAM_TYPES = ("float", "int", "bool", "string", "enum", "color", "position",
               "direction", "rotation", "scale", "transform", "file", "vector")
JOINT_TYPES = ("fixed", "revolute", "prismatic", "spherical")

_current = contextvars.ContextVar("callform_build", default=None)
_REGISTRY = {}  # kind -> {name: PartFunction}
_UNSET = object()


# ---------------------------------------------------------------- helpers
def _is_glob(pat):
    return "*" in pat or "?" in pat


def _glob(pat, path):
    """Glob where only * (any chars, incl. '/') and ? match; '[' is literal (paths contain [i])."""
    rx = "".join(".*" if c == "*" else "." if c == "?" else re.escape(c) for c in pat)
    return re.fullmatch(rx, path) is not None


def _jsonable(v):
    if v is None or isinstance(v, (bool, int, str)):
        return v
    if isinstance(v, float):
        return v if math.isfinite(v) else repr(v)
    if isinstance(v, Frame):
        return v.to_dict()
    if isinstance(v, dict):
        return {str(k): _jsonable(x) for k, x in v.items()}
    if isinstance(v, (list, tuple, set, frozenset)):
        return [_jsonable(x) for x in v]
    return repr(v)


def _floats(v, n, what):
    try:
        out = tuple(float(c) for c in v)
    except TypeError:
        raise ValueError(f"{what} must be a sequence of {n} numbers") from None
    if len(out) != n:
        raise ValueError(f"{what} must have {n} components, got {len(out)}")
    return out


def _coerce(ptype, value, choices):
    """Coerce a raw value to an ordinary Python value for the semantic type."""
    if ptype == "float":
        return float(value)
    if ptype == "int":
        if isinstance(value, float) and not value.is_integer():
            raise ValueError(f"int param got non-integral {value}")
        return int(value)
    if ptype == "bool":
        if not isinstance(value, bool):
            raise ValueError("bool param needs a bool")
        return value
    if ptype in ("string", "file"):
        return str(value)
    if ptype == "enum":
        if value not in choices:
            raise ValueError(f"{value!r} not in choices {list(choices)}")
        return value
    if ptype == "color":  # RGB or RGBA floats 0..1, or '#rrggbb[aa]'
        if isinstance(value, str):
            h = value.lstrip("#")
            if len(h) not in (6, 8):
                raise ValueError("color hex must be #rrggbb or #rrggbbaa")
            return tuple(int(h[i:i + 2], 16) / 255 for i in range(0, len(h), 2))
        c = tuple(float(x) for x in value)
        if len(c) not in (3, 4):
            raise ValueError("color needs 3 or 4 components")
        return c
    if ptype == "position":
        return _floats(value, 3, "position")
    if ptype == "direction":  # normalised
        d = _floats(value, 3, "direction")
        n = math.sqrt(sum(c * c for c in d))
        if n == 0:
            raise ValueError("direction must be non-zero")
        return tuple(c / n for c in d)
    if ptype == "rotation":  # Euler XYZ degrees (3) or quaternion (4); returned as Euler degrees if 3
        r = tuple(float(x) for x in value)
        if len(r) not in (3, 4):
            raise ValueError("rotation needs 3 (euler degrees) or 4 (quaternion) components")
        return r
    if ptype == "scale":  # scalar broadcast to 3
        if isinstance(value, (int, float)) and not isinstance(value, bool):
            return (float(value),) * 3
        return _floats(value, 3, "scale")
    if ptype == "transform":  # Frame, or 4x4 matrix -> returns Frame / matrix list
        if isinstance(value, Frame):
            return value
        m = [[float(c) for c in row] for row in value]
        if len(m) != 4 or any(len(r) != 4 for r in m):
            raise ValueError("transform must be a Frame or 4x4 matrix")
        return m
    if ptype == "vector":  # arbitrary-length float list
        return [float(c) for c in value]
    raise ValueError(f"unknown param type {ptype!r}")


# ---------------------------------------------------------------- tree
class Node:
    """One recorded call of a part."""

    def __init__(self, name, kind, path, parent, func_name, args):
        self.name, self.kind, self.path, self.parent = name, kind, path, parent
        self.function = func_name
        self.args = args
        self.children = []
        self.params = {}
        self.outputs = {}
        self.ports = {}
        self.joints = {}
        self.replaced_by = None
        self.error = None
        self._counters = {}

    def walk(self):
        yield self
        for c in self.children:
            yield from c.walk()

    def to_dict(self):
        return {
            "path": self.path, "name": self.name, "kind": self.kind,
            "function": self.function, "args": _jsonable(self.args),
            "replaced_by": self.replaced_by, "error": self.error,
            "params": {k: _jsonable(v) for k, v in self.params.items()},
            "outputs": {k: _jsonable(v) for k, v in self.outputs.items()},
            "ports": {k: v for k, v in self.ports.items()},
            "joints": {k: v for k, v in self.joints.items()},
            "children": [c.to_dict() for c in self.children],
        }


class Build:
    """A recording session. Use as a context manager (see `build`).

    overrides: {path_or_glob: {param: value}}; exact paths win over globs.
    replacements: {path_or_glob: callable}.
    """

    def __init__(self, overrides=None, replacements=None, *, seed=None):
        if seed is None and "CALLFORM_SEED" in os.environ:
            seed = int(os.environ["CALLFORM_SEED"])
        if seed is not None and type(seed) is not int:
            raise TypeError("seed must be an integer or None")
        self.seed = seed
        self.overrides = dict(overrides or {})
        self.replacements = dict(replacements or {})
        self.roots = []
        self._stack = []
        self._counters = {}
        self._token = None

    def __enter__(self):
        self._token = _current.set(self)
        return self

    def __exit__(self, *exc):
        _current.reset(self._token)
        return False

    # -- lookup
    def _match(self, table, path):
        if path in table:
            return table[path]
        for pat, val in table.items():
            if _is_glob(pat) and _glob(pat, path):
                return val
        return _UNSET

    def _override_for(self, path, name):
        for pat in [path] + [p for p in self.overrides if p != path]:
            if pat != path and not (_is_glob(pat) and _glob(pat, path)):
                continue
            ov = self.overrides.get(pat)
            if ov and name in ov:
                return ov[name]
        return _UNSET

    @property
    def current(self):
        return self._stack[-1] if self._stack else None

    def nodes(self):
        for r in self.roots:
            yield from r.walk()

    def node(self, path):
        for n in self.nodes():
            if n.path == path:
                return n
        raise KeyError(path)

    def candidates(self, path):
        """Registered functions of the node's kind whose signature could accept its call args."""
        n = self.node(path)
        return find_candidates(n.kind, *n._call[0], **n._call[1])

    # -- export
    def to_overrides(self):
        """Freeze recorded parameter values as exact-path overrides."""
        return {n.path: {k: v["value"] for k, v in n.params.items()}
                for n in self.nodes() if n.params}

    def to_dict(self):
        return {"version": 1, **({"seed": self.seed} if self.seed is not None else {}),
                "tree": [r.to_dict() for r in self.roots],
                "registry": registry_to_dict(),
                "params": {n.path: {k: _jsonable(v) for k, v in n.params.items()} for n in self.nodes() if n.params},
                "ports": {n.path: n.ports for n in self.nodes() if n.ports},
                "joints": {n.path: n.joints for n in self.nodes() if n.joints},
                "conventions": {"handedness": "right", "up": "Z", "forward": "+X", "units": "m",
                                "angles": "degrees", "quaternion": "x,y,z,w"}}

    def to_json(self, **kw):
        return json.dumps(self.to_dict(), **kw)


def build(overrides=None, replacements=None, *, seed=None):
    return Build(overrides, replacements, seed=seed)


# ---------------------------------------------------------------- parts
class PartFunction:
    def __init__(self, fn, kind, name):
        self.fn, self.kind, self.name = fn, kind, name
        self.signature = inspect.signature(fn)
        functools.update_wrapper(self, fn)

    def accepts(self, *args, **kwargs):
        try:
            self.signature.bind(*args, **kwargs)
            return True
        except TypeError:
            return False

    def __call__(self, *args, **kwargs):
        b = _current.get()
        if b is None:
            return self.fn(*args, **kwargs)
        stable_id = kwargs.pop("_id", None)
        parent = b.current
        counters = parent._counters if parent else b._counters
        if stable_id is not None:
            seg = f"{self.name}#{stable_id}"
            if seg in counters:
                raise ValueError(f"duplicate instance id {seg!r}")
            counters[seg] = 1
            index = None
        else:
            index = counters.get(self.name, 0)
            counters[self.name] = index + 1
            seg = f"{self.name}[{index}]"
        path = f"{parent.path}/{seg}" if parent else seg
        node = Node(self.name, self.kind, path, parent, self.fn.__qualname__, self._bind(args, kwargs))
        node._call = (args, kwargs)
        (parent.children if parent else b.roots).append(node)
        fn = self.fn
        rep = b._match(b.replacements, path)
        if rep is not _UNSET:
            # Run the replacement's raw function inside *this* node's scope so
            # its params/ports/children belong to the original instance path.
            fn = rep.fn if isinstance(rep, PartFunction) else rep
            node.replaced_by = getattr(fn, "__qualname__", repr(fn))
        b._stack.append(node)
        try:
            return fn(*args, **kwargs)
        except BaseException as e:
            node.error = f"{type(e).__name__}: {e}"
            raise
        finally:
            b._stack.pop()

    def _bind(self, args, kwargs):
        try:
            ba = self.signature.bind(*args, **kwargs)
            ba.apply_defaults()
            return dict(ba.arguments)
        except TypeError:
            return {"args": list(args), "kwargs": dict(kwargs)}

    def __repr__(self):
        return f"<part {self.name} kind={self.kind!r}>"


def part(fn=None, *, kind=None, name=None):
    """Decorator: `@part` or `@part(kind="wheel")`. Registers the function by kind."""
    def deco(f):
        pf = PartFunction(f, kind or "part", name or f.__name__)
        _REGISTRY.setdefault(pf.kind, {})[f.__module__ + "." + f.__qualname__] = pf
        return pf
    return deco(fn) if fn is not None else deco


def registry():
    return {k: list(v.values()) for k, v in _REGISTRY.items()}


def registry_to_dict():
    return {k: [{"name": p.name, "function": key, "signature": str(p.signature)}
                for key, p in v.items()] for k, v in _REGISTRY.items()}


def find_candidates(kind, *args, **kwargs):
    """Parts of `kind` whose signature can bind these args. Potential compatibility only:
    nothing is checked about types or the behaviour of the function."""
    return [p for p in _REGISTRY.get(kind, {}).values() if p.accepts(*args, **kwargs)]


# ---------------------------------------------------------------- in-part API
def _need_node(what):
    b = _current.get()
    if b is None:
        return None, None  # plain Python call outside a build: declarations are no-ops
    if b.current is None:
        raise RuntimeError(f"{what}() must be called inside a @part")
    return b, b.current


def param(name, default, type="float", *, choices=None, min=None, max=None, label=None,
          unit=None, description=None, ui=None, sample=None):
    """Declare a parameter; returns an ordinary Python value (override > seeded sample > default).

    A sampler receives a private random.Random for this path and name.
    Outside a recorded build it returns the coerced default."""
    if type not in PARAM_TYPES:
        raise ValueError(f"unknown param type {type!r}; expected one of {PARAM_TYPES}")
    if type == "enum" and not choices:
        raise ValueError("enum params require choices")
    b = _current.get()
    node = b.current if b else None
    dv = _coerce(type, default, choices)
    if node is None:
        return dv
    if name in node.params:
        raise ValueError(f"param {name!r} declared twice in {node.path}")
    ov = b._override_for(node.path, name)
    sampled = ov is _UNSET and sample is not None and b.seed is not None
    if sampled:
        # A structured key keeps streams independent of declaration order.
        key = json.dumps([b.seed, node.path, name], separators=(",", ":"))
        value = _coerce(type, sample(random.Random(key)), choices)
    else:
        value = dv if ov is _UNSET else _coerce(type, ov, choices)
    if type in ("float", "int") and ((min is not None and value < min) or (max is not None and value > max)):
        raise ValueError(f"{node.path}:{name}={value} outside [{min}, {max}]")
    meta = {k: v for k, v in dict(choices=choices, min=min, max=max, label=label, unit=unit,
                                  description=description, ui=ui).items() if v is not None}
    if sample is not None:
        meta["sampled"] = sampled
    node.params[name] = {"type": type, "default": dv, "value": value,
                         "overridden": ov is not _UNSET, **meta}
    return value


def output(name, value, semantic=None):
    """Record a semantic output (e.g. a mesh, a mass, a bounding box); returns value."""
    _, node = _need_node("output")
    if node is None:
        return value
    node.outputs[name] = {"semantic": semantic, "value": value}
    return value


def port(name, position=(0, 0, 0), orientation=None, *, euler_deg=None, kind=None):
    """Named attachment frame in the part's local coordinates. Orientation is a
    quaternion (x,y,z,w), or use euler_deg. Returns a Frame."""
    _, node = _need_node("port")
    if node is not None and name in node.ports:
        raise ValueError(f"port {name!r} declared twice in {node.path}")
    if euler_deg is not None:
        orientation = euler_to_quaternion(euler_deg)
    f = Frame(position, orientation if orientation is not None else (0, 0, 0, 1))
    if node is not None:
        node.ports[name] = {**f.to_dict(), "kind": kind}
    return f


def joint(name, type, parent_port, child_port, *, axis=(0, 0, 1), limits=None,
          spring=None, damping=None, parent=None, child=None):
    """Declare a joint on the current part between two ports.

    parent_port / child_port: port names. `parent` / `child`: instance paths that own
    them (None means unresolved; `parent` defaults to the declaring part). axis is in the joint
    frame (parent port). limits=(lo, hi): degrees for revolute, metres for prismatic,
    cone half-angle degrees for spherical. spring={'stiffness':..,'rest':..}; damping=float.
    Metadata only: no physics is simulated."""
    if type not in JOINT_TYPES:
        raise ValueError(f"unknown joint type {type!r}; expected one of {JOINT_TYPES}")
    _, node = _need_node("joint")
    if node is not None and name in node.joints:
        raise ValueError(f"joint {name!r} declared twice in {node.path}")
    if limits is not None:
        if type == "fixed":
            raise ValueError("fixed joints have no limits")
        if type == "spherical":
            limits = (float(limits),) if isinstance(limits, (int, float)) else tuple(float(x) for x in limits)
        else:
            limits = _floats(limits, 2, "limits")
            if limits[0] > limits[1]:
                raise ValueError("limits must be (lo, hi) with lo <= hi")
    ax = None
    if type in ("revolute", "prismatic"):
        ax = _floats(axis, 3, "axis")
        n = math.sqrt(sum(c * c for c in ax))
        if n == 0:
            raise ValueError("axis must be non-zero")
        ax = [c / n for c in ax]
    spec = {"type": type, "parent_port": parent_port, "child_port": child_port,
            "parent": parent or (node.path if node else None), "child": child, "axis": ax, "limits": list(limits) if limits else None,
            "spring": spring, "damping": damping}
    if node is not None:
        node.joints[name] = spec
    return spec
