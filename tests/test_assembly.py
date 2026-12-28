import copy
import json
import math
import os
import shutil
import struct
import sys

import pytest

from callform import assembly
from callform.assembly import fk
from callform.cli import main

HERE = os.path.dirname(os.path.abspath(__file__))
GOLDEN = os.path.join(HERE, "fixtures", "assembly_golden.json")
EXAMPLE = os.path.join(HERE, "..", "examples", "assembly")
SRC = os.path.join(HERE, "..", "src")
SCHEMAS = os.path.join(SRC, "callform", "assembly", "schemas")


def golden():
    with open(GOLDEN) as f:
        return json.load(f)


def close_q(a, b, tol):
    d = sum(x * y for x, y in zip(a, b))
    return abs(abs(d) - 1) < tol


def test_golden_covers_all_types():
    types = {j["type"] for c in golden()["cases"] for j in c["assembly"]["joints"]}
    assert types == set(fk.JOINT_DOFS) and len(types) == 9


@pytest.mark.parametrize("case", golden()["cases"], ids=lambda c: c["name"])
def test_golden_fk(case):
    tol = golden()["tolerance"]
    world = fk.solve(case["assembly"], case["ports"], case.get("values"))
    assert set(world) == set(case["expected"])
    for iid, exp in case["expected"].items():
        for a, b in zip(sum(world[iid], []), sum(exp["matrix"], [])):
            assert abs(a - b) < tol
        for space, m in (("callform", world[iid]), ("gltf", fk.to_gltf(world[iid]))):
            p = fk.pose(m)
            assert all(abs(a - b) < tol for a, b in zip(p["position"], exp[space]["position"]))
            assert close_q(p["quaternion"], exp[space]["quaternion"], 1e-7)


def _two(jtype, port_p=None, port_c=None, **joint):
    ports = {"c": {"p": port_p or {}, "q": port_c or {}}}
    asm = {"components": {"c": {}}, "instances": {"a": {"component": "c"}, "b": {"component": "c"}},
           "root": "a", "joints": [dict(id="j", type=jtype, parent={"instance": "a", "port": "p"},
                                        child={"instance": "b", "port": "q"}, **joint)]}
    return asm, ports


def test_zero_value_ports_coincide():
    p = {"position": [1, 2, 3], "quaternion": [0, 0, 0.7071067811865476, 0.7071067811865476]}
    q = {"position": [-0.5, 0.25, 0], "quaternion": [0.5, 0.5, 0.5, 0.5]}
    for t in fk.JOINT_DOFS:
        extra = {"pitch": 0.1} if t == "helical" else {}
        asm, ports = _two(t, p, q, **extra)
        w = fk.solve(asm, ports)
        wp = fk.mul(w["a"], fk.frame_matrix(p))
        wq = fk.mul(w["b"], fk.frame_matrix(q))
        assert all(abs(x - y) < 1e-12 for x, y in zip(sum(wp, []), sum(wq, [])))


def test_hand_checked_values():
    asm, ports = _two("revolute", {"position": [1, 0, 0]}, initial={"angle": 90})
    pos = fk.pose(fk.solve(asm, ports)["b"])
    assert pos["position"] == pytest.approx([1, 0, 0])  # rotation about port Z, origin on axis
    assert pos["quaternion"] == pytest.approx([0, 0, math.sqrt(.5), math.sqrt(.5)])
    # helical: one revolution advances +pitch (right) / -pitch (left)
    for hand, sign in (("right", 1), ("left", -1)):
        asm, ports = _two("helical", pitch=0.2, handedness=hand, initial={"angle": 360})
        assert fk.pose(fk.solve(asm, ports)["b"])["position"] == pytest.approx([0, 0, 0.2 * sign])
    # spherical order: Rz(rz) Ry(ry) Rx(rx)
    asm, ports = _two("spherical", initial={"rx": 90, "rz": 90})
    m = fk.solve(asm, ports)["b"]
    expect = fk.mul(fk.rot_z(90), fk.rot_x(90))
    assert sum(m, []) == pytest.approx(sum(expect, []))
    # planar: translation in the joint XY plane, then rotation
    asm, ports = _two("planar", initial={"x": 1, "y": 2, "angle": 90})
    m = fk.solve(asm, ports)["b"]
    assert [m[0][3], m[1][3], m[2][3]] == pytest.approx([1, 2, 0])


def test_gltf_conversion():
    m = fk.translation(1, 2, 3)  # x fwd, y left, z up
    assert fk.pose(fk.to_gltf(m))["position"] == pytest.approx([1, 3, -2])
    q = fk.pose(fk.to_gltf(fk.rot_z(90)))["quaternion"]  # yaw about up -> about glTF +Y
    assert q == pytest.approx([0, math.sqrt(.5), 0, math.sqrt(.5)])


def test_constraints_do_not_drive_and_limits_enforced():
    case = [c for c in golden()["cases"] if c["name"] == "chain_with_constraint_edge"][0]
    a = fk.solve(case["assembly"], case["ports"])
    b = copy.deepcopy(case["assembly"])
    b["constraints"] = []
    assert a == fk.solve(b, case["ports"])
    with pytest.raises(fk.FKError):
        fk.solve(b, case["ports"], {"j3": {"offset": 1.0}})
    with pytest.raises(fk.FKError):
        fk.solve(b, case["ports"], {"j3": {"angle": 1.0}})


# ---- schemas / validation ------------------------------------------------------------
def test_json_schemas_accept_fixtures():
    jsonschema = pytest.importorskip("jsonschema")
    with open(os.path.join(SCHEMAS, "assembly-1.schema.json")) as f:
        asm_schema = json.load(f)
    jsonschema.Draft202012Validator.check_schema(asm_schema)
    for c in golden()["cases"]:
        doc = dict(c["assembly"], schema="callform.assembly/1")
        doc["components"] = {k: {"model": "a.glb", "descriptor": "a.json"} for k in doc["components"]}
        jsonschema.validate(doc, asm_schema)
    with open(os.path.join(EXAMPLE, "assembly.json")) as f:
        jsonschema.validate(json.load(f), asm_schema)
    with open(os.path.join(SCHEMAS, "component-1.schema.json")) as f:
        cs = json.load(f)
    jsonschema.Draft202012Validator.check_schema(cs)
    c = assembly.Component("x")
    c.port("p", (1, 2, 3), euler_deg=(10, 20, 30))
    jsonschema.validate(c.to_dict("x.glb"), cs)
    jsonschema.validate(dict(c.to_dict("x.glb"), extras={"plugin": {"seed": 42}}), cs)
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.validate(dict(c.to_dict("x.glb"), extras=[]), cs)
    bad = dict(doc, joints=[dict(doc["joints"][0], type="helical")])  # missing pitch
    bad["joints"][0].pop("pitch", None)
    with pytest.raises(jsonschema.ValidationError):
        jsonschema.validate(bad, asm_schema)


def _codes(doc, base="/nonexistent", files=False):
    return {i["code"] for i in assembly.validate_assembly(doc, base, check_files=files)}


def base_doc():
    return {"schema": "callform.assembly/1",
            "components": {"c": {"model": "m.glb", "descriptor": "c.json"}},
            "instances": {"a": {"component": "c"}, "b": {"component": "c"}, "d": {"component": "c"}},
            "root": "a",
            "joints": [
                {"id": "j1", "type": "revolute", "parent": {"instance": "a"}, "child": {"instance": "b"}},
                {"id": "j2", "type": "prismatic", "parent": {"instance": "b"}, "child": {"instance": "d"},
                 "limits": {"offset": {"min": 0, "max": 1}}, "initial": {"offset": 0.5}}]}


def test_validation_rules():
    assert _codes(base_doc()) == set()
    cases = {
        "schema_mismatch": lambda d: d.update(schema="x"),
        "unknown_key": lambda d: d.update(bogus=1),
        "unknown_component": lambda d: d["instances"]["b"].update(component="zz"),
        "unknown_instance": lambda d: d.update(root="zz"),
        "multiple_parents": lambda d: d["joints"].append(
            {"id": "j3", "type": "fixed", "parent": {"instance": "a"}, "child": {"instance": "d"}}),
        "not_in_tree": lambda d: d["joints"].pop(),
        "unknown_joint_type": lambda d: d["joints"][0].update(type="ball"),
        "unknown_dof": lambda d: d["joints"][0].update(initial={"offset": 1}),
        "initial_out_of_range": lambda d: d["joints"][1].update(initial={"offset": 2}),
        "limit_invalid": lambda d: d["joints"][1].update(limits={"offset": {"min": 2, "max": 1}}),
        "pitch_invalid": lambda d: d["joints"][0].update(type="helical"),
        "duplicate_id": lambda d: d["joints"][1].update(id="j1"),
        "root_has_parent": lambda d: d["joints"].append(
            {"id": "j3", "type": "fixed", "parent": {"instance": "d"}, "child": {"instance": "a"}}),
        "path_invalid": lambda d: d["components"]["c"].update(model="../x.glb"),
        "value_invalid": lambda d: d["joints"][0].update(initial={"angle": "1"}),
        "self_edge": lambda d: d["joints"][0].update(child={"instance": "a"}),
    }
    for code, mut in cases.items():
        d = base_doc()
        mut(d)
        assert code in _codes(d), code
    d = base_doc()  # cycle b<->d unreachable from root
    d["joints"] = [{"id": "x", "type": "fixed", "parent": {"instance": "b"}, "child": {"instance": "d"}},
                   {"id": "y", "type": "fixed", "parent": {"instance": "d"}, "child": {"instance": "b"}}]
    assert "not_in_tree" in _codes(d)
    # constraints may close loops
    d = base_doc()
    d["constraints"] = [{"id": "loop", "type": "spherical", "parent": {"instance": "d"},
                         "child": {"instance": "a"}}]
    assert _codes(d) == set()
    # continuous rotation and unbounded limits
    d = base_doc()
    d["joints"][0]["limits"] = {"angle": {"min": None, "max": 10}}
    d["joints"][1]["limits"] = {"offset": None}
    assert _codes(d) == set()


# ---- SDK ---------------------------------------------------------------------------
def test_component_sdk(tmp_path):
    assembly.clear_registry()
    c = assembly.component("w", "large")
    c.port("hub", (0, 0, 0.1), euler_deg=(0, 90, 0))
    with pytest.raises(ValueError):
        assembly.component("w", "large")
    with pytest.raises(ValueError):
        c.port("hub")
    assert assembly.component("w", "preview") is not c and len(assembly.components()) == 2
    p = c.write(str(tmp_path), "w.glb")
    d = json.load(open(p))
    assert d["schema"] == "callform.component/1" and d["variant"] == "large"
    assert d["ports"]["hub"]["quaternion"] == pytest.approx([0, math.sqrt(.5), 0, math.sqrt(.5)])
    assert not assembly.validate_component(d)
    assembly.clear_registry()


@pytest.mark.parametrize("extras", [{}, {"plugin": {"params": [42, True, None, "木"]}}])
def test_component_extras(tmp_path, extras):
    assembly.clear_registry()
    try:
        c = assembly.component("tree", extras=extras)
        c.write(tmp_path, "tree.glb")
        doc = json.loads((tmp_path / "component.json").read_text())
        assert doc["extras"] == extras
        assert not assembly.validate_component(doc)
        assert assembly.validate_component(dict(doc, extra={}))[0]["code"] == "unknown_key"
    finally:
        assembly.clear_registry()


@pytest.mark.parametrize("value", [None, [], "text", 1, {"bad": float("nan")}])
def test_invalid_component_extras(value):
    doc = assembly.Component("tree").to_dict("tree.glb")
    assert "extras" not in doc
    assert assembly.validate_component(dict(doc, extras=value))[0]["path"] == "/extras"
    if value is not None:
        with pytest.raises(ValueError, match="extras"):
            assembly.Component("tree", extras=value)


def test_fk_module_is_stdlib_only():
    src = open(os.path.join(SRC, "callform", "assembly", "fk.py")).read()
    imports = [l for l in src.splitlines() if l.startswith(("import ", "from "))]
    assert imports == ["import math"]


# ---- CLI + example ----------------------------------------------------------------------
@pytest.fixture
def example(tmp_path, monkeypatch):
    dst = str(tmp_path / "ex")
    shutil.copytree(EXAMPLE, dst, ignore=shutil.ignore_patterns("build", "__pycache__"))
    for dp, _, fns in os.walk(dst):
        if "callform.toml" in fns:
            p = os.path.join(dp, "callform.toml")
            t = open(p).read().replace('"python3"', json.dumps(sys.executable))
            open(p, "w").write(t)
    monkeypatch.setenv("PYTHONPATH", SRC + os.pathsep + os.environ.get("PYTHONPATH", ""))
    return dst


def run(capsys, *argv):
    code = main(list(argv))
    cap = capsys.readouterr()
    return code, cap.out, cap.err


def test_cli_example_flow(example, capsys):
    code, out, _ = run(capsys, "assembly", "validate", example, "--json")
    doc = json.loads(out)
    assert code == 1 and not doc["ok"]
    assert {i["code"] for i in doc["issues"]} == {"artifact_missing"}

    code, out, _ = run(capsys, "assembly", "list", example, "--json")
    doc = json.loads(out)
    assert code == 0 and doc["instances"] == 8 and doc["joints"] == 7
    comps = {c["id"]: c for c in doc["components"]}
    assert comps["wheel"]["instances"] == 2 and comps["wheel_large"]["build"]["variant"] == "large"
    assert not comps["wheel"]["model"]["exists"]

    code, out, _ = run(capsys, "assembly", "build", example, "--component", "wheel",
                       "--component", "wheel_large", "--json")
    doc = json.loads(out)
    assert code == 0 and [b["component"] for b in doc["builds"]] == ["wheel", "wheel_large"]
    assert not os.path.exists(os.path.join(example, "build", "chassis"))

    code, out, _ = run(capsys, "assembly", "build", example, "--json")
    assert code == 0 and all(b["ok"] for b in json.loads(out)["builds"])
    code, out, _ = run(capsys, "assembly", "validate", os.path.join(example, "assembly.json"), "--json")
    assert code == 0 and json.loads(out)["issues"] == []

    # GLB sanity
    with open(os.path.join(example, "build", "wheel", "wheel.glb"), "rb") as f:
        magic, ver, length = struct.unpack("<III", f.read(12))
        f.seek(0, 2)
        assert magic == 0x46546C67 and ver == 2 and length == f.tell()

    # FK of the example from its descriptors
    base = example
    asm = json.load(open(os.path.join(base, "assembly.json")))
    ports, _ = assembly.validate.load_ports(base, asm)
    w = fk.solve(asm, ports)
    assert set(w) == set(asm["instances"])
    # boom pitch 30 deg about turret-frame -Y, pan 20: boom axis x points up 30 deg
    bx = [w["boom"][i][0] for i in range(3)]
    assert bx[2] == pytest.approx(math.sin(math.radians(30)))
    # extend moves probe 0.1 along the boom axis
    tip = [w["boom"][i][3] + 0.5 * bx[i] + 0.1 * bx[i] for i in range(3)]
    assert [w["probe"][i][3] for i in range(3)] == pytest.approx(tip)

    # explicit usage errors
    assert run(capsys, "assembly", "build", example, "--component", "nope", "--json")[0] == 2
    assert run(capsys, "assembly", "validate", os.path.join(example, "none.json"))[0] == 2

    # tampering is detected
    os.remove(os.path.join(example, "build", "probe", "component.json"))
    code, out, _ = run(capsys, "assembly", "validate", example, "--json")
    assert code == 1


def test_component_builds_independently_with_existing_cli(example, capsys):
    out = os.path.join(example, "elsewhere")
    code, o, _ = run(capsys, "build", os.path.join(example, "components", "wheel"),
                     "--mode", "large", "--output", out, "--json")
    assert code == 0 and json.loads(o)["ok"]
    d = json.load(open(os.path.join(out, "component.json")))
    assert d["variant"] == "large" and not assembly.validate_component(d)


# ---- port kind --------------------------------------------------------------------------
def test_port_kind_sdk_and_validation():
    assembly.clear_registry()
    c = assembly.component("k")
    c.port("a", kind="m3-bolt")
    c.port("b")
    d = c.to_dict("k.glb")
    assert d["ports"]["a"]["kind"] == "m3-bolt" and "kind" not in d["ports"]["b"]
    assert not assembly.validate_component(d)
    with pytest.raises(ValueError):
        c.port("c", kind="")
    d["ports"]["b"]["kind"] = 3
    assert [i["code"] for i in assembly.validate_component(d)] == ["kind_invalid"]
    assembly.clear_registry()


def _kind_doc(ka, kb):
    ports = {"c": {"p": {"kind": ka} if ka else {}, "q": {"kind": kb} if kb else {}}}
    asm, _ = _two("fixed")
    return asm, ports


@pytest.mark.parametrize("ka,kb,bad", [("x", "x", False), ("x", "y", True), ("x", "X", True),
                                       ("x", None, False), (None, "y", False), (None, None, False)])
def test_port_kind_compat(ka, kb, bad):
    asm, ports = _kind_doc(ka, kb)
    edge = asm["joints"][0]
    for sect in ("joints", "constraints"):
        doc = dict(asm, schema=assembly.ASSEMBLY_SCHEMA, joints=[], constraints=[])
        doc[sect] = [edge]
        iss = assembly.validate.Issues()
        assembly.validate._edge(edge, "/%s/0" % sect, iss, doc, ports, sect == "joints")
        assert ("port_kind_mismatch" in [i["code"] for i in iss]) == bad


def test_port_kind_in_files(tmp_path):
    base = str(tmp_path)
    for name, kind in (("a", "bolt"), ("b", "nut")):
        c = assembly.Component(name)
        c.port("p", kind=kind)
        c.write(os.path.join(base, name), name + ".glb")
        _glb(os.path.join(base, name, name + ".glb"))
    doc = {"schema": assembly.ASSEMBLY_SCHEMA,
           "components": {n: {"model": n + "/" + n + ".glb", "descriptor": n + "/component.json"}
                          for n in "ab"},
           "instances": {"a": {"component": "a"}, "b": {"component": "b"}}, "root": "a",
           "joints": [{"id": "j", "type": "fixed", "parent": {"instance": "a", "port": "p"},
                       "child": {"instance": "b", "port": "p"}}]}
    assert _codes(doc, base, files=True) == {"port_kind_mismatch"}
    # kind is also checked for a missing port name gracefully
    doc["joints"][0]["child"] = {"instance": "b"}
    assert _codes(doc, base, files=True) == set()


# ---- GLB export -------------------------------------------------------------------------
def _png():
    import zlib

    def chunk(t, d):
        c = struct.pack(">I", len(d)) + t + d
        return c + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    raw = zlib.compress(b"\0\xff\x00\x00")
    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", 1, 1, 8, 2, 0, 0, 0))
            + chunk(b"IDAT", raw) + chunk(b"IEND", b""))


def _glb(path, tri=((0, 0, 0), (1, 0, 0), (0, 1, 0)), color=(1, 0, 0, 1), textured=False,
         nodes_extra=False):
    from callform.assembly import export as X
    pos = b"".join(struct.pack("<3f", *p) for p in tri)
    blob = pos
    bvs = [{"buffer": 0, "byteOffset": 0, "byteLength": len(pos)}]
    g = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
         "nodes": [{"mesh": 0, "name": "geo"}],
         "meshes": [{"name": "geo", "primitives": [{"attributes": {"POSITION": 0}, "material": 0}]}],
         "materials": [{"pbrMetallicRoughness": {"baseColorFactor": list(color)}}],
         "accessors": [{"bufferView": 0, "componentType": 5126, "count": 3, "type": "VEC3"}]}
    if textured:
        png = _png()
        blob += b"\0" * (-len(blob) % 4)
        bvs.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(png)})
        blob += png
        g["images"] = [{"bufferView": 1, "mimeType": "image/png"}]
        g["samplers"] = [{}]
        g["textures"] = [{"source": 0, "sampler": 0}]
        g["materials"][0]["pbrMetallicRoughness"]["baseColorTexture"] = {"index": 0}
    g["bufferViews"], g["buffers"] = bvs, [{"byteLength": len(blob)}]
    os.makedirs(os.path.dirname(path), exist_ok=True)
    X.write_glb(path, g, blob)


def _mini_assembly(base):
    """arm: base --revolute(90deg, port tilted)--> link1 ; base --fixed--> link2 (same comp)."""
    for n, tex in (("base", False), ("link", True)):
        c = assembly.Component(n)
        if n == "base":
            c.port("shoulder", (1, 2, 0.5), euler_deg=(0, 0, 90))
            c.port("fix", (0, 0, 1))
        else:
            c.port("root", (0.25, 0, 0))
        c.write(os.path.join(base, n), n + ".glb")
        _glb(os.path.join(base, n, n + ".glb"), textured=tex)
    doc = {"schema": assembly.ASSEMBLY_SCHEMA, "name": "mini",
           "components": {n: {"model": n + "/" + n + ".glb", "descriptor": n + "/component.json"}
                          for n in ("base", "link")},
           "instances": {"base": {"component": "base"}, "l1": {"component": "link"},
                         "l2": {"component": "link"}},
           "root": "base", "root_transform": {"position": [10, 0, 0]},
           "joints": [{"id": "j1", "type": "revolute",
                       "parent": {"instance": "base", "port": "shoulder"},
                       "child": {"instance": "l1", "port": "root"}, "initial": {"angle": 90}},
                      {"id": "j2", "type": "fixed", "parent": {"instance": "l1"},
                       "child": {"instance": "l2", "port": "root"}}]}
    p = os.path.join(base, "assembly.json")
    with open(p, "w") as f:
        json.dump(doc, f)
    return p, doc


def _load_glb(path):
    from callform.assembly import export as X
    g, b = X.read_glb(path)
    return g, b


def _node_world(g, name_to_idx_root=0):
    """World 4x4 (glTF axes) by node name, composing TRS down the scene."""
    out = {}

    def walk(i, parent):
        n = g["nodes"][i]
        m = fk.quaternion_to_matrix(n.get("rotation", [0, 0, 0, 1]), n.get("translation", [0, 0, 0]))
        w = fk.mul(parent, m)
        if "extras" in n and "instance" in n["extras"]:
            out[n["name"]] = w
        for c in n.get("children", []):
            walk(c, w)
    for r in g["scenes"][0]["nodes"]:
        walk(r, fk.identity())
    return out


def test_export_mini(tmp_path, capsys):
    p, doc = _mini_assembly(str(tmp_path))
    out = str(tmp_path / "o" / "mini.glb")
    code, o, _ = run(capsys, "assembly", "export", p, "--output", out, "--json")
    info = json.loads(o)
    assert code == 0 and info["ok"] and info["instances"] == 3
    g, b = _load_glb(out)
    # shared meshes: 2 components -> 2 meshes, both link instances reference the same mesh
    assert len(g["meshes"]) == 2
    link_meshes = []
    names = {n["name"]: i for i, n in enumerate(g["nodes"]) if "extras" in n and "instance" in n["extras"]}
    assert set(names) == {"base", "l1", "l2"}
    for inst in ("l1", "l2"):
        kid = g["nodes"][names[inst]]["children"][0]
        link_meshes.append(g["nodes"][kid]["mesh"])
    assert link_meshes[0] == link_meshes[1]
    # one deduplicated material/texture/image per distinct content, embedded image survives
    assert len(g["materials"]) == 2 and len(g["textures"]) == 1 and len(g["images"]) == 1
    bv = g["bufferViews"][g["images"][0]["bufferView"]]
    assert b[bv["byteOffset"]: bv["byteOffset"] + 8] == b"\x89PNG\r\n\x1a\n"
    mat = [m for m in g["materials"] if "baseColorTexture" in m["pbrMetallicRoughness"]]
    assert mat[0]["pbrMetallicRoughness"]["baseColorTexture"]["index"] == 0
    # nesting follows the joint tree: base > l1 > l2
    assert names["l1"] in g["nodes"][names["base"]]["children"]
    assert names["l2"] in g["nodes"][names["l1"]]["children"]
    # transforms equal FK converted to glTF axes
    ports, _ = assembly.validate.load_ports(str(tmp_path), doc)
    world = fk.solve(doc, ports)
    got = _node_world(g)
    for iid, m in world.items():
        exp = fk.to_gltf(m)
        assert sum(got[iid], []) == pytest.approx(sum(exp, []), abs=1e-6)
    assert world["base"][0][3] == 10
    # vertex geometry: the link's triangle lands where FK says
    kid = g["nodes"][names["l1"]]["children"][0]
    mesh = g["meshes"][g["nodes"][kid]["mesh"]]
    acc = g["accessors"][mesh["primitives"][0]["attributes"]["POSITION"]]
    off = g["bufferViews"][acc["bufferView"]]["byteOffset"]
    v = struct.unpack_from("<9f", b, off)
    assert v == (0, 0, 0, 1, 0, 0, 0, 1, 0)  # untouched local geometry, no baked transform


def test_export_errors(tmp_path, capsys):
    p, doc = _mini_assembly(str(tmp_path))
    out = str(tmp_path / "o.glb")
    os.remove(str(tmp_path / "link" / "link.glb"))
    code, o, _ = run(capsys, "assembly", "export", p, "-o", out, "--json")
    assert code == 1 and json.loads(o)["error"]["code"] == "assembly_invalid" and not os.path.exists(out)
    assert run(capsys, "assembly", "export", str(tmp_path / "x.json"), "-o", out)[0] == 2
    with pytest.raises(SystemExit):
        main(["assembly", "export", p])  # --output is required


def test_export_example_and_stdlib(example, capsys, tmp_path):
    assert run(capsys, "assembly", "build", example, "--json")[0] == 0
    out = str(tmp_path / "rover.glb")
    code, o, e = run(capsys, "assembly", "export", example, "--output", out)
    assert code == 0, e
    g, b = _load_glb(out)
    asm = json.load(open(os.path.join(example, "assembly.json")))
    ports, _ = assembly.validate.load_ports(example, asm)
    world = fk.solve(asm, ports)
    got = _node_world(g)
    assert set(got) == set(asm["instances"])
    for iid, m in world.items():
        assert sum(got[iid], []) == pytest.approx(sum(fk.to_gltf(m), []), abs=1e-6)
    # four wheels, two components -> shared meshes (one per component, 6 components)
    assert len(g["meshes"]) == 6
    src = open(os.path.join(SRC, "callform", "assembly", "export.py")).read()
    mods = {l.split()[1].split(".")[0] for l in src.splitlines() if l.startswith(("import ", "from "))}
    assert mods <= {"hashlib", "json", "os", "struct", "fk", "validate"} | {""}


def test_composite_reuses_legacy_rover(example, tmp_path):
    assert main(["assembly", "build", example]) == 0
    path = os.path.join(example, "assembly.json")
    rover = assembly.Component.load(path)
    scene = assembly.Component("fleet")
    scene.place(rover, id="first")
    scene.place(rover, id="second", scale=2, position=(10, 0, 0))
    fleet = scene.write(tmp_path / "fleet")
    loaded = assembly.Component.load(fleet, root=tmp_path)
    expected = assembly.build_gltf(path)[2]
    actual = loaded.pose().evaluate().world
    for iid, matrix in expected.items():
        for row, ref in zip(actual["first/" + iid].to_matrix(), matrix):
            assert row == pytest.approx(ref, abs=1e-9)
        assert actual["second/" + iid].scale == 2
    loaded.export(tmp_path / "fleet.glb")
