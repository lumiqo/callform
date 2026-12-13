"""Regenerates assembly_golden.json from the Python reference FK.

    python tests/fixtures/make_assembly_golden.py

The checked-in JSON is the cross-language contract; other implementations (e.g. GDScript)
must reproduce ``expected`` within ``tolerance``. Quaternions compare up to sign (q == -q).
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "src"))
from callform.assembly import fk  # noqa: E402

S2 = 0.7071067811865476
# nontrivial port frames, in component-local Callform coordinates
PORTS = {
    "base": {"out": {"position": [1.0, 0.0, 0.0], "quaternion": [0, 0, 0, 1]},
             "tilted": {"position": [0.0, 0.5, 0.25], "quaternion": [S2, 0, 0, S2]}},   # +90 about X
    "link": {"in": {"position": [0.0, 0.0, 0.0], "quaternion": [0, S2, 0, S2]},          # +90 about Y
             "out": {"position": [0.0, 0.0, 0.5], "quaternion": [0, 0, S2, S2]},          # +90 about Z
             "mid": {"position": [0.2, -0.1, 0.3], "quaternion": [0.5, 0.5, 0.5, 0.5]}},  # 120 about (1,1,1)
}
TYPE_CASES = {  # type -> (extra joint fields, values)
    "fixed": ({}, {}),
    "revolute": ({}, {"angle": 90}),
    "prismatic": ({}, {"offset": 0.25}),
    "cylindrical": ({}, {"angle": 30, "offset": -0.4}),
    "spherical": ({}, {"rx": 30, "ry": 45, "rz": 60}),
    "universal": ({}, {"rx": 30, "ry": 60}),
    "planar": ({}, {"x": 0.3, "y": -0.2, "angle": 45}),
    "helical": ({"pitch": 0.1}, {"angle": 720 + 90}),
    "free": ({}, {"x": 0.1, "y": 0.2, "z": 0.3, "rx": 10, "ry": 20, "rz": 30}),
}


def two_instance(jtype, extra, initial, name=None, **top):
    j = dict(id="j", type=jtype, parent={"instance": "a", "port": "tilted"},
             child={"instance": "b", "port": "mid"}, initial=initial)
    j.update(extra)
    asm = {"schema": "callform.assembly/1", "components": {"base": {}, "link": {}},
           "instances": {"a": {"component": "base"}, "b": {"component": "link"}},
           "root": "a", "joints": [j]}
    asm.update(top)
    return {"name": name or jtype, "assembly": asm, "ports": PORTS}


def cases():
    out = [two_instance(t, e, v) for t, (e, v) in TYPE_CASES.items()]
    out.append(two_instance("helical", {"pitch": 0.1, "handedness": "left"}, {"angle": 360},
                            name="helical_left"))
    out.append(two_instance("revolute", {}, {"angle": 90}, name="revolute_root_transform",
                            root_transform={"position": [1, 2, 3], "quaternion": [0, 0, S2, S2]}))
    # chain: a -> b -> c -> d with different joint types, plus constraint-only closing edge
    chain = {
        "schema": "callform.assembly/1",
        "components": {"base": {}, "link": {}},
        "instances": {"a": {"component": "base"}, "b": {"component": "link"},
                      "c": {"component": "link"}, "d": {"component": "link"}},
        "root": "a",
        "joints": [
            {"id": "j1", "type": "revolute", "parent": {"instance": "a", "port": "out"},
             "child": {"instance": "b", "port": "in"}, "initial": {"angle": 30}},
            {"id": "j2", "type": "universal", "parent": {"instance": "b", "port": "out"},
             "child": {"instance": "c", "port": "in"}, "initial": {"rx": 20, "ry": -40}},
            {"id": "j3", "type": "prismatic", "parent": {"instance": "c", "port": "mid"},
             "child": {"instance": "d", "port": "in"}, "initial": {"offset": 0.15},
             "limits": {"offset": {"min": 0, "max": 0.3}}},
        ],
        "constraints": [
            {"id": "loop", "type": "spherical", "parent": {"instance": "d", "port": "out"},
             "child": {"instance": "a", "port": "tilted"}},
        ],
    }
    out.append({"name": "chain_with_constraint_edge", "assembly": chain, "ports": PORTS})
    # same chain evaluated with explicit runtime values overriding initial
    out.append({"name": "chain_runtime_values", "assembly": chain, "ports": PORTS,
                "values": {"j1": {"angle": -75}, "j2": {"rx": 0, "ry": 10},
                           "j3": {"offset": 0.3}}})
    return out


def main():
    res = []
    for c in cases():
        world = fk.solve(c["assembly"], c["ports"], c.get("values"))
        c["expected"] = {}
        for iid, m in world.items():
            c["expected"][iid] = {"callform": fk.pose(m), "gltf": fk.pose(fk.to_gltf(m)),
                                  "matrix": m}
        res.append(c)
    doc = {"schema": "callform.assembly.golden/1", "tolerance": 1e-9,
           "note": "expected.callform: Callform coordinates; expected.gltf: glTF Y-up; "
                   "matrix: 4x4 row-major, Callform coordinates",
           "cases": res}
    with open(os.path.join(HERE, "assembly_golden.json"), "w") as f:
        json.dump(doc, f, indent=1)
        f.write("\n")


if __name__ == "__main__":
    main()
