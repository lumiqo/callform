"""Expand ownership paths, then solve the independent transform tree."""

from . import fk
from . import validate as v
from .composition import join
from .export import _Combined, _trs, write_glb
from .loader import check
from .transform import Transform


class Evaluation:
    def __init__(self, root, values):
        self.nodes = {}
        self.children = {}
        self.joints = {}
        self.edges = {}
        self.ids = set()
        self.values = {}
        self.world = {"": Transform()}
        self.parents = {}
        self.expand("", root, set())
        for path, c in self.nodes.items():
            for name in c.sources:
                self.resolve_port(path, name)
            for joint in c.joints:
                self.edge(path, joint, True)
            for constraint in c.constraints:
                self.edge(path, constraint, False)
        # More external occurrences override defaults in referenced definitions.
        for path, (_, inst) in reversed(list(self.children.items())):
            self.override(path, inst.get("joint_values", {}))
        self.override("", values)
        for path in self.children:
            self.solve(path, set())

    def expand(self, path, c, active):
        if c in active:
            raise ValueError("component cycle at " + path)
        active.add(c)
        self.nodes[path] = c
        for name in [c.id, c.variant, *c.sources, *c.ports]:
            if not v.ID_RE.fullmatch(name):
                raise ValueError("invalid id " + name)
        for name, d in c.instances.items():
            sub = join(path, name)
            if not v.ID_RE.fullmatch(name) or d["component"] not in c.refs:
                raise ValueError("invalid instance " + sub)
            issues = v.Issues()
            v._keys(
                d,
                {
                    "component",
                    "transform",
                    "parent",
                    "anchor",
                    "inherit_scale",
                    "joint_values",
                    "extras",
                },
                sub,
                issues,
            )
            if "extras" in d:
                v._check_extras(d["extras"])
            if "transform" in d:
                v._frame(d["transform"], sub, issues, "transform", ("scale",))
                if not isinstance(d.get("inherit_scale", True), bool):
                    raise ValueError("invalid inherit_scale")
            elif {"parent", "anchor", "inherit_scale"} & d.keys():
                raise ValueError("expected transform at " + sub)
            check(issues)
            self.children[sub] = (path, d)
            self.expand(sub, c.refs[d["component"]], active)
        active.remove(c)

    def target(self, path, ep):
        if set(ep) - {"instance", "port"}:
            raise ValueError("invalid endpoint")
        name = ep["instance"]
        target = path if name == "$self" else join(path, name)
        if target not in self.nodes:
            raise ValueError("unknown instance " + target)
        return target

    def resolve_port(self, path, name):
        while name in self.nodes[path].sources:
            ep = self.nodes[path].sources[name]
            sub = self.target(path, ep)
            if sub == path:
                raise ValueError("port source must descend")
            path, name = sub, ep["port"]
        c = self.nodes[path]
        if name not in c.ports:
            raise ValueError(f"unknown port {path}:{name}")
        f = c.ports[name]
        return path, Transform(f.position, f.quaternion), c.kinds.get(name)

    def frame(self, path, ep):
        target = self.target(path, ep)
        return (
            self.resolve_port(target, ep["port"])
            if "port" in ep
            else (target, Transform(), None)
        )

    def port(self, path, name):
        target, t, _ = self.resolve_port(path, name)
        return self.world[target].compose(t)

    def edge(self, path, j, drives):
        # Reuse v1 DOF, limits and kind validation with local endpoint names.
        insts = {}
        ports = {}
        for side in ("parent", "child"):
            ep = j[side]
            _, _, kind = self.frame(path, ep)
            n = ep["instance"]
            insts[n] = dict(component=n)
            ports.setdefault(n, {})[ep.get("port")] = dict(kind=kind)
        issues = v.Issues()
        v._edge(j, path, issues, dict(instances=insts), ports, drives)
        check(issues)
        key = join(path, j["id"])
        if key in self.ids:
            raise ValueError("duplicate edge " + key)
        self.ids.add(key)
        if drives:
            child = j["child"]["instance"]
            sub = join(path, child)
            if child not in self.nodes[path].instances or sub in self.edges:
                raise ValueError("expected one direct child " + sub)
            self.edges[sub] = key
            self.joints[key] = j

    def override(self, path, values):
        for name, params in values.items():
            key = join(path, name)
            if key not in self.joints or not all(v._num(a) for a in params.values()):
                raise ValueError("invalid joint override " + key)
            self.values.setdefault(key, {}).update(params)

    def solve(self, path, active):
        if path in self.world:
            return self.world[path]
        if path in active:
            raise ValueError("transform cycle at " + path)
        active.add(path)
        owner, d = self.children[path]
        if ("transform" in d) == (path in self.edges):
            raise ValueError("expected exactly one placement at " + path)
        if path in self.edges:
            key = self.edges[path]
            j = self.joints[key]
            ep = j["parent"]
            anchor = j["child"].get("port")
            motion = Transform.from_matrix(
                fk.motion(j, fk.joint_values(j, self.values.get(key)))
            )
        else:
            ep = d.get("parent", {"instance": "$self"})
            anchor = d.get("anchor")
            motion = Transform.read(d["transform"])
        parent, port, _ = self.frame(owner, ep)
        if parent.startswith(path + "/"):
            raise ValueError("cannot parent to descendant " + path)
        self.parents[path] = parent
        t = self.solve(parent, active).compose(port).compose(motion)
        if not d.get("inherit_scale", True):
            # Ignore the parent's scale, not the scale of the owning definition:
            # placing the owner larger must enlarge everything it contains.
            scale = self.world[owner].scale * motion.scale
            t = Transform(t.position, t.rotation, scale)
        if anchor is not None:
            if anchor not in self.nodes[path].ports:
                raise ValueError("expected fixed anchor " + str(anchor))
            t = t.compose(self.resolve_port(path, anchor)[1].inverse())
        active.remove(path)
        self.world[path] = t
        return t

    def export(self, path):
        self.nodes[""].check_saved()
        out = _Combined()
        indices = {}
        for name, t in self.world.items():
            c = self.nodes[name]
            if name:
                t = self.world[self.parents[name]].inverse().compose(t)
            trs = _trs(t.rigid())
            trs["scale"] = [t.scale] * 3
            if c.model not in out.templates:
                if c.model:
                    out.add_component(c.model, c.model)
                else:
                    out.templates[None] = {"roots": []}
            extras = dict(component=c.id)
            if name:  # the root is not an instance
                extras["instance"] = name
            idx = out.add_instance(name or c.id, c.model, trs, extras)
            indices[name] = idx
            if name:
                out.g["nodes"][indices[self.parents[name]]].setdefault(
                    "children", []
                ).append(idx)
        out.g["scenes"][0]["nodes"] = [indices[""]]
        g, b = out.finish()
        for k in ("meshes", "accessors"):
            if not g[k]:
                del g[k]
        write_glb(path, g, b)
