"""Cross-file composition, occurrence-local poses and GLB hierarchy."""

import json
from pathlib import Path

import pytest
from assembly.glb import box, write_glb

from callform.assembly import Component, Transform
from callform.assembly.export import read_glb
from callform.cli import main


def leaf(root):
    c = Component("part")
    c.port("base", (0, 0, -1))
    c.port("surface", (1, 0, 0))
    c.write(root / "part", "part.glb")
    write_glb(root / "part/part.glb", box(0, 1, 0, 1, -1, 1))
    return c


def city(root):
    part = leaf(root)
    bridge = Component("bridge")
    deck = bridge.attach(
        part,
        id="deck",
        joint="revolute",
        joint_id="lift",
        limits={"angle": {"min": 0, "max": 90}},
    )
    bridge.expose_port("road", deck.port("surface"))
    bridge.write(root / "bridge")
    c = Component("city")
    a = c.place(bridge, id="a", scale=2, position=(10, 0, 0))
    c.place(bridge, id="b", joint_values={"lift": {"angle": 45}})
    c.place(
        part,
        id="box",
        parent=a.port("road"),
        position=(2, 0, 0),
        anchor="base",
        inherit_scale=False,
    )
    c.place(
        part, id="car", parent=a.instance("deck"), position=(3, 0, 0), anchor="base"
    )
    c.write(root / "city")
    return c


def test_pose(tmp_path):
    c = city(tmp_path)
    p = c.pose().set_joint("a/lift", angle=90)
    assert p.world_transform("box").position == pytest.approx((10, 6, 1))
    assert p.world_transform("car").position == pytest.approx((10, 6, 2))
    assert p.world_port("road", "a").position == pytest.approx((10, 2, 0))
    assert p.world_port("road", "b").position == pytest.approx((2**-0.5, 2**-0.5, 0))
    p.export(tmp_path / "pose.glb")
    g, _ = read_glb(tmp_path / "pose.glb")
    assert len(g["meshes"]) == 1
    nodes = {n["name"]: n for n in g["nodes"]}
    assert g["nodes"].index(nodes["box"]) in nodes["a/deck"]["children"]
    assert nodes["box"]["scale"] == [0.5] * 3
    assert nodes["box"]["translation"] == pytest.approx([3, 0.5, 0])
    assert nodes["a/deck"]["rotation"] == pytest.approx([0, 2**-0.5, 0, 2**-0.5])
    original = Component.load(c.path, root=tmp_path)
    assert original.world_transform("box").position == pytest.approx((16, 0, 1))
    p.apply()
    c.write(tmp_path / "city")
    c.export(tmp_path / "after.glb")
    assert (
        main(
            [
                "component",
                "export",
                str(c.path),
                "--root",
                str(tmp_path),
                "-o",
                str(tmp_path / "reload.glb"),
            ]
        )
        == 0
    )
    assert (
        len(
            {
                (tmp_path / k).read_bytes()
                for k in ("pose.glb", "after.glb", "reload.glb")
            }
        )
        == 1
    )
    with pytest.raises(ValueError):
        c.pose().set_joint("b/lift", angle=100).evaluate()


def test_schema(tmp_path):
    schema = pytest.importorskip("jsonschema")
    city(tmp_path)
    spec = json.loads(
        (
            Path(__file__).parents[1]
            / "src/callform/assembly/schemas/component-2.schema.json"
        ).read_text()
    )
    for k in ["city", "bridge"]:
        schema.validate(json.loads((tmp_path / k / "component.json").read_text()), spec)


def test_paths(tmp_path):
    c = city(tmp_path)
    with pytest.raises(ValueError, match="outside"):
        Component.load(c.path)
    (tmp_path / "callform.toml").touch()
    Component.load(c.path)
    doc = json.loads(c.path.read_text())
    doc["components"]["bridge"]["descriptor"] = "./component.json"
    c.path.write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="cycle"):
        Component.load(c.path)
    (tmp_path / "city/link").symlink_to(tmp_path / "bridge", target_is_directory=True)
    doc["components"]["bridge"]["descriptor"] = "link/component.json"
    c.path.write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="outside"):
        Component.load(c.path, root=c.path.parent)


def test_nested(tmp_path):
    c = city(tmp_path)
    crane = Component("crane")
    crane.attach(c, id="town", joint="prismatic", joint_id="up", initial={"offset": 1})
    crane.attach(c.refs["part"], id="extra", parent="town/a/deck")
    crane.write(tmp_path / "crane")
    crane = Component.load(crane.path, root=tmp_path)
    p = crane.pose().set_joint("town/a/lift", angle=90)
    assert p.world_transform("town/car").position == pytest.approx((10, 6, 3))
    assert p.world_transform("extra").scale == 2
    p.apply()
    assert crane.world_transform("town/car").position == pytest.approx((10, 6, 3))


def test_legacy(tmp_path):
    part = leaf(tmp_path)
    doc = dict(
        schema="callform.assembly/1",
        components={
            "p": {"model": "part/part.glb", "descriptor": "part/component.json"}
        },
        instances={"x": {"component": "p"}},
        root="x",
        root_transform=dict(position=[1, 2, 3]),
    )
    path = tmp_path / "assembly.json"
    path.write_text(json.dumps(doc))
    c = Component("container")
    c.place(Component.load(path), id="a", scale=3)
    assert c.world_transform("a/x").position == (3, 6, 9)


def test_cycles_and_placement(tmp_path):
    c = city(tmp_path)
    c.instances["a"]["parent"] = {"instance": "car"}
    with pytest.raises(ValueError, match="cycle"):
        c.validate()
    c.instances["a"].pop("parent")
    c.instances["a"].pop("transform")
    with pytest.raises(ValueError, match="exactly one"):
        c.validate()
    c.place(c)
    with pytest.raises(ValueError, match="cycle"):
        c.validate()


def test_math():
    t = Transform((4, 2, 1), (1, 3, 5, 7), 0.25)
    assert t.inverse().transform_point(t.transform_point((1, 2, 3))) == pytest.approx(
        (1, 2, 3)
    )
    assert Transform.from_matrix(t.to_matrix()).rotation == pytest.approx(t.rotation)
    m = t.to_matrix()
    m[0][1] += 1
    with pytest.raises(ValueError):
        Transform.from_matrix(m)
    for s in (0, -1, float("nan"), True):
        with pytest.raises(ValueError):
            Transform(scale=s)


def test_mixed_component_and_shared_defaults(tmp_path):
    part = leaf(tmp_path)
    part.attach(
        Component("pin"),
        id="pin",
        parent=part.port_ref("surface"),
        joint="prismatic",
        joint_id="travel",
    )
    defaults = {"travel": {"offset": 2}}
    parent = Component("pair")
    parent.place(part, id="left", joint_values=defaults)
    parent.place(part, id="right", joint_values=defaults)
    parent.pose().set_joint("left/travel", offset=3).apply()
    assert parent.world_transform("left/pin").position == (1, 0, 3)
    assert parent.world_transform("right/pin").position == (1, 0, 2)
    assert defaults["travel"]["offset"] == 2


def test_rejects_invalid_attachment(tmp_path):
    c = city(tmp_path)
    c.instances["a"]["anchor"] = "road"
    with pytest.raises(ValueError, match="fixed anchor"):
        c.validate()
    del c.instances["a"]["anchor"]
    c.refs["bridge"].instances["deck"]["transform"] = {}
    with pytest.raises(ValueError, match="exactly one"):
        c.validate()


def test_empty_and_cli(tmp_path, capsys):
    root = Component("root")
    root.write(tmp_path)
    for cmd in ("validate", "tree", "inspect"):
        assert main(["component", cmd, str(tmp_path)]) == 0
    root.export(tmp_path / "empty.glb")
    g, _ = read_glb(tmp_path / "empty.glb")
    assert g["nodes"][0]["name"] == "root"
    assert "meshes" not in g


def test_street(tmp_path):
    tree = leaf(tmp_path)
    street = Component("street")
    for i in range(100):
        street.place(tree, position=(i * 5, 0, 0), anchor="base", yaw=i * 37, scale=1.2)
    path = street.write(tmp_path / "street")
    loaded = Component.load(path, root=tmp_path)
    graph = loaded.pose().evaluate()
    assert len(graph.world) == 101
    for i in range(100):
        assert graph.port(f"part_{i+1}", "base").position == pytest.approx((i * 5, 0, 0))
    loaded.export(tmp_path / "street.glb")
    g, _ = read_glb(tmp_path / "street.glb")
    assert len(g["meshes"]) == 1
    assert sum("mesh" in node for node in g["nodes"]) == 100
