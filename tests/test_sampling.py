import json
import random

import pytest

from callform import build, param, part


@part
def panel(extra=False):
    if extra:
        param("extra", 0, sample=lambda r: r.random())
    return (param("width", 1, sample=lambda r: r.uniform(0.5, 2)),
            param("height", 1, sample=lambda r: r.uniform(0.5, 2)))


def test_independent_streams_and_replay():
    state = random.getstate()
    with build(seed=0) as b:
        left = panel(_id="left")
        right = panel(_id="right")
    assert left != right and left[0] != left[1]
    assert state == random.getstate()
    assert json.loads(b.to_json())["seed"] == 0
    with build(seed=0, overrides={"panel#*": {"width": 3}}) as varied:
        assert panel(True, _id="right") == (3, right[1])
        assert panel(True, _id="left") == (3, left[1])
    props = varied.node("panel#left").params
    assert props["width"]["overridden"] and not props["width"]["sampled"]
    assert props["height"]["sampled"] and props["height"]["default"] == 1
    with build(seed=1):
        assert panel(_id="left") != left
    with build(seed=1, overrides=b.to_overrides()):
        assert panel(_id="left") == left
        assert panel(_id="right") == right


def test_sampler_skipped_and_validated(monkeypatch):
    monkeypatch.delenv("CALLFORM_SEED", raising=False)

    @part
    def count():
        return param("n", 1, "int", max=5, sample=lambda r: "6")

    assert count() == 1
    with build() as b:
        assert count() == 1
    assert "seed" not in b.to_dict()
    with build(seed=42, overrides={"count[0]": {"n": "4"}}):
        assert count() == 4
    with build(seed=42), pytest.raises(ValueError, match="outside"):
        count()
    with pytest.raises(TypeError):
        build(seed=1.2)
