"""Regenerates composition_golden.json from the Python reference implementation.

    python tests/fixtures/make_composition_golden.py

Cross-language contract for callform.component/2. ``files`` maps descriptor paths to
their content; evaluate ``entry`` with the optional pose ``values``. Models are omitted.
"""
import json
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "src"))
from callform.assembly import Component  # noqa: E402

S2 = 0.7071067811865476


def descriptor(id, **kw):
    return {"schema": "callform.component/2", "id": id, "ports": {}, **kw}


def refs(*names):
    return {n: {"descriptor": "../%s/component.json" % n} for n in names}


FILES = {
    "part/component.json": descriptor("part", ports={
        "base": {"position": [0.5, 0, -2], "quaternion": [0, 0, S2, S2]},
        "top": {"position": [1, 0, 0.25]}}),
    "bridge/component.json": descriptor(
        "bridge", components=refs("part"), instances={"deck": {"component": "part"}},
        joints=[{"id": "lift", "type": "cylindrical", "parent": {"instance": "$self", "port": "hinge"},
                 "child": {"instance": "deck", "port": "base"}, "initial": {"angle": 10, "offset": 0.5}}],
        ports={"hinge": {"position": [0, 1, 0], "quaternion": [S2, 0, 0, S2]},
               "road": {"source": {"instance": "deck", "port": "top"}}}),
    "city/component.json": descriptor(
        "city", components=refs("bridge", "part"), instances={
            "tree": {"component": "part", "anchor": "base",
                     "transform": {"position": [20, 3, 0], "quaternion": [0, 0, 0.6, 0.8], "scale": 1.5}},
            "a": {"component": "bridge", "transform": {"position": [10, 0, 0], "scale": 2},
                  "joint_values": {"lift": {"angle": 30}}},
            "car": {"component": "part", "parent": {"instance": "a", "port": "road"}, "anchor": "base",
                    "transform": {"position": [2, 0, 0], "scale": 0.75}},
            "box": {"component": "part", "parent": {"instance": "a/deck"}, "anchor": "base",
                    "inherit_scale": False, "transform": {"position": [3, 0, 0], "scale": 0.75}}}),
    "country/component.json": descriptor(
        "country", components=refs("city"), instances={
            "c": {"component": "city", "transform": {"position": [0, 100, 0], "scale": 3},
                  "joint_values": {"a/lift": {"offset": -0.25}}}}),
}
CASES = [("anchor_scale_parent", "city", {}), ("nested_overrides_and_owner_scale", "country", {}),
         ("pose_values", "country", {"c/a/lift": {"angle": 75}})]


def evaluate(files, entry, values):
    with tempfile.TemporaryDirectory() as tmp:
        for name, doc in files.items():
            path = Path(tmp, name)
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(doc), encoding="utf8")
        pose = Component.load(Path(tmp, entry)).pose()
        for joint, dofs in values.items():
            pose.set_joint(joint, **dofs)
        return {k: {"position": list(t.position), "quaternion": list(t.rotation), "scale": t.scale}
                for k, t in pose.evaluate().world.items()}


def main():
    cases = []
    for name, entry, values in CASES:
        entry += "/component.json"
        cases.append({"name": name, "entry": entry, "values": values,
                      "expected": evaluate(FILES, entry, values)})
    doc = {"schema": "callform.composition.golden/1", "tolerance": 1e-9,
           "note": "Callform coordinates; keys are ownership paths, '' is the entry component",
           "files": FILES, "cases": cases}
    (HERE / "composition_golden.json").write_text(json.dumps(doc, indent=1) + "\n", encoding="utf8")


if __name__ == "__main__":
    main()
