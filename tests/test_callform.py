import json
import pytest
import callform
from callform import part, param, port, joint, output, Frame
from rover import rover, wheel, spiked_wheel, sensor_wheel


def test_plain_call_outside_build():
    assert wheel(0.2) == 0.2


def test_paths_and_indices():
    with callform.build() as b:
        rover()
    paths = [n.path for n in b.nodes()]
    assert paths[0] == "rover[0]"
    assert "rover[0]/chassis[0]" in paths
    assert "rover[0]/wheel#left0" in paths and len([p for p in paths if "wheel" in p]) == 6


def test_sibling_indices_and_nested():
    @part(kind="t_leaf")
    def leaf(): return 1

    @part
    def top():
        leaf(); leaf()
        return 0
    with callform.build() as b:
        top(); top()
    assert [n.path for n in b.nodes()] == ["top[0]", "top[0]/leaf[0]", "top[0]/leaf[1]", "top[1]", "top[1]/leaf[0]", "top[1]/leaf[1]"]


def test_duplicate_id():
    with callform.build():
        wheel(_id="a")
        with pytest.raises(ValueError):
            wheel(_id="a")


def test_override_and_glob():
    with callform.build(overrides={"rover[0]/wheel#left0": {"radius": 0.3},
                                   "rover[0]/wheel#*": {"radius": 0.2}}) as b:
        rover()
    assert b.node("rover[0]/wheel#left0").params["radius"]["value"] == 0.3
    p = b.node("rover[0]/wheel#left1").params["radius"]
    assert p["value"] == 0.2 and p["default"] == 0.15 and p["overridden"]
    assert not b.node("rover[0]/chassis[0]").params["length"]["overridden"]


def test_replacement_preserves_scope():
    with callform.build(replacements={"rover[0]/wheel#right2": spiked_wheel}) as b:
        rover()
    n = b.node("rover[0]/wheel#right2")
    assert n.replaced_by.endswith("spiked_wheel") and "spikes" in n.params
    assert n.function.endswith("wheel")  # original recorded
    assert len([x for x in b.nodes() if x.name == "wheel"]) == 6  # no new node


def test_replacement_plain_function_and_exception():
    def boom(*a, **k):
        raise RuntimeError("x")
    with callform.build(replacements={"wheel[0]": boom}) as b:
        with pytest.raises(RuntimeError):
            wheel()
        wheel()  # stack restored; next sibling works
    assert b.node("wheel[0]").error == "RuntimeError: x"
    assert b.node("wheel[1]").error is None
    assert b.current is None


def test_candidates():
    names = {p.name for p in callform.find_candidates("wheel", 0.15)}
    assert {"wheel", "spiked_wheel"} <= names and "sensor_wheel" not in names
    with callform.build() as b:
        wheel(_id="a")
    assert {p.name for p in b.candidates("wheel#a")} >= {"wheel", "spiked_wheel"}


def test_param_types():
    with callform.build() as b:
        @part
        def p():
            r = {}
            r["f"] = param("f", 1, "float"); r["i"] = param("i", 2, "int")
            r["b"] = param("b", True, "bool"); r["s"] = param("s", "x", "string")
            r["e"] = param("e", "a", "enum", choices=["a", "b"])
            r["c"] = param("c", "#ff0000", "color")
            r["pos"] = param("pos", [1, 2, 3], "position")
            r["d"] = param("d", (0, 0, 2), "direction")
            r["rot"] = param("rot", (0, 0, 90), "rotation")
            r["sc"] = param("sc", 2, "scale")
            r["t"] = param("t", Frame(), "transform")
            r["fi"] = param("fi", "a.obj", "file")
            r["v"] = param("v", [1, 2, 3, 4], "vector")
            return r
        r = p()
    assert r["f"] == 1.0 and isinstance(r["f"], float) and r["c"] == (1.0, 0.0, 0.0)
    assert r["d"] == (0, 0, 1) and r["sc"] == (2.0,) * 3 and r["v"] == [1, 2, 3, 4]
    json.dumps(b.to_dict())


def test_param_validation():
    with pytest.raises(ValueError):
        param("e", "z", "enum", choices=["a"])
    with callform.build(overrides={"wheel[0]": {"radius": -1}}):
        with pytest.raises(ValueError):
            wheel()


def test_ports_joints_export():
    with callform.build() as b:
        rover()
    d = json.loads(b.to_json())
    hub = d["ports"]["rover[0]/wheel#left0"]["hub"]
    assert hub["axes"]["z"][1] == pytest.approx(-1) or abs(hub["axes"]["z"][1]) == pytest.approx(1)
    j = d["joints"]["rover[0]"]["drive_left_0"]
    assert j["type"] == "revolute" and j["child"] == "rover[0]/wheel#left0" and j["damping"] == 0.1
    assert len(d["joints"]["rover[0]"]) == 6
    assert "wheel" in d["registry"]


def test_joint_validation():
    with callform.build():
        @part
        def j():
            with pytest.raises(ValueError):
                joint("a", "ball", "p", "c")
            with pytest.raises(ValueError):
                joint("a", "fixed", "p", "c", limits=(0, 1))
            with pytest.raises(ValueError):
                joint("a", "revolute", "p", "c", limits=(2, 1))
            joint("s", "prismatic", "p", "c", limits=(0, 0.1), spring={"stiffness": 5})
            joint("t", "spherical", "p", "c", limits=30)
        j()


def test_frame_matrix():
    f = Frame.from_euler((1, 2, 3), (0, 0, 90))
    m = f.matrix()
    assert m[0][1] == pytest.approx(-1) and m[1][0] == pytest.approx(1) and m[0][3] == 1


def test_declarations_outside_build_are_noops():
    assert port("p").position == (0, 0, 0)
    assert output("o", 3) == 3


def test_declarations_in_build_outside_part_error():
    with callform.build():
        with pytest.raises(RuntimeError):
            port("p")
