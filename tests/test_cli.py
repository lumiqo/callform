import json
import os
import shutil
import subprocess
import sys

import pytest

from callform.cli import main

HERE = os.path.dirname(os.path.abspath(__file__))
FIXTURE = os.path.join(HERE, "..", "examples", "project")
SRC = os.path.join(HERE, "..", "src")


def _env():
    e = dict(os.environ)
    e["PYTHONPATH"] = SRC + os.pathsep + e.get("PYTHONPATH", "")
    return e


def make_project(root, name="Crate", gen_dir=None):
    """Copy the fixture into root, rewriting commands to use this interpreter."""
    shutil.copytree(FIXTURE, root)
    m = os.path.join(root, "callform.toml")
    txt = open(m).read().replace('"python3"', json.dumps(sys.executable))
    txt = txt.replace('"Crate"', json.dumps(name))
    open(m, "w").write(txt)
    return root


@pytest.fixture(autouse=True)
def _pp(monkeypatch):
    monkeypatch.setenv("PYTHONPATH", _env()["PYTHONPATH"])


def run(capsys, *argv):
    code = main(list(argv))
    cap = capsys.readouterr()
    return code, cap.out, cap.err


def write_manifest(d, body):
    os.makedirs(d, exist_ok=True)
    with open(os.path.join(d, "callform.toml"), "w") as f:
        f.write(body)


MIN = """[build.preview]
command = ["x"]
[artifacts]
model = "m"
metadata = "j"
"""


def test_discover_multiple_nested_malformed_skip(tmp_path, capsys):
    make_project(str(tmp_path / "a b" / "one"), "One")
    make_project(str(tmp_path / "a b" / "one" / "nested"), "Nested")
    write_manifest(str(tmp_path / "bad"), "[project\nnope")
    write_manifest(str(tmp_path / "bad2"), '[build.render]\ncommand=["x"]\n[artifacts]\nmodel="m"\n')
    write_manifest(str(tmp_path / "node_modules" / "p"), MIN)
    write_manifest(str(tmp_path / ".git" / "p"), MIN)
    code, out, _ = run(capsys, "discover", str(tmp_path), "--json")
    d = json.loads(out)
    assert code == 0 and d["ok"] and d["schema"] == 1
    assert [p["name"] for p in d["projects"]] == ["One", "Nested"]
    assert len(d["errors"]) == 2
    assert all(e["code"] == "manifest_invalid" for e in d["errors"])
    assert not os.path.exists(tmp_path / "a b" / "one" / "build")  # no builds
    code2, out2, _ = run(capsys, "discover", str(tmp_path), "--json")
    assert out == out2  # deterministic


def test_discover_human_and_missing_root(tmp_path, capsys):
    make_project(str(tmp_path / "p"))
    code, out, _ = run(capsys, "discover", str(tmp_path))
    assert code == 0 and "Crate" in out
    code, out, _ = run(capsys, "discover", str(tmp_path / "nope"), "--json")
    assert code == 2 and json.loads(out)["error"]["code"] == "root_not_found"


def test_inspect_dir_and_manifest_path(tmp_path, capsys):
    p = make_project(str(tmp_path / "my proj"))
    for target in (p, os.path.join(p, "callform.toml")):
        code, out, _ = run(capsys, "inspect", target, "--json")
        d = json.loads(out)
        assert code == 0 and d["name"] == "Crate"
        assert sorted(d["modes"]) == ["preview", "render"]
        pv = d["modes"]["preview"]
        assert pv["output"] == os.path.join(p, "build", "preview")
        assert pv["required"] == ["model", "metadata"]
        assert d["modes"]["render"]["required"] == ["model", "metadata", "preview"]
        assert pv["artifacts"]["model"]["exists"] is False
    code, out, _ = run(capsys, "inspect", p)
    assert code == 0 and "missing" in out


def test_inspect_errors(tmp_path, capsys):
    code, out, _ = run(capsys, "inspect", str(tmp_path), "--json")
    assert code == 2 and json.loads(out)["error"]["code"] == "manifest_not_found"
    write_manifest(str(tmp_path / "b"), "garbage = ")
    code, out, _ = run(capsys, "inspect", str(tmp_path / "b"), "--json")
    assert code == 2 and json.loads(out) == {
        "schema": 1, "ok": False,
        "error": {"code": "manifest_invalid", "message": json.loads(out)["error"]["message"],
                  "path": str(tmp_path / "b" / "callform.toml")}}


def test_default_build_and_overrides(tmp_path, capsys):
    p = make_project(str(tmp_path / "sp ace"))
    code, out, err = run(capsys, "build", p, "--json")
    d = json.loads(out)  # stdout stays parseable
    assert code == 0 and d["ok"] and d["exit_status"] == 0 and d["duration_seconds"] >= 0
    assert "generator:" not in out
    outdir = os.path.join(p, "build", "preview")
    assert d["output"] == outdir
    assert json.load(open(d["overrides"])) == {}
    assert d["artifacts"]["preview"]["exists"] is False and d["missing"] == []
    meta1 = json.load(open(os.path.join(outdir, "callform.json")))
    assert meta1["params"]["crate[0]"]["width"]["value"] == 1.0

    ov = tmp_path / "ov dir" / "o.json"
    ov.parent.mkdir()
    ov.write_text(json.dumps({"crate[0]": {"width": 3.0}}))
    outdir2 = str(tmp_path / "custom out")
    code, out, _ = run(capsys, "build", os.path.join(p, "callform.toml"), "--overrides",
                       str(ov), "--output", outdir2, "--json")
    d = json.loads(out)
    assert code == 0 and d["output"] == outdir2 and d["overrides"] == str(ov)
    meta2 = json.load(open(os.path.join(outdir2, "callform.json")))
    assert meta2["params"]["crate[0]"]["width"]["value"] == 3.0
    assert "v 3 0 0" in open(os.path.join(outdir2, "model.obj")).read()


def test_relative_paths(tmp_path, capsys, monkeypatch):
    p = make_project(str(tmp_path / "proj"))
    (tmp_path / "o.json").write_text("{}")
    monkeypatch.chdir(tmp_path)
    code, out, _ = run(capsys, "build", "proj", "--overrides", "o.json", "--output", "rel",
                       "--json")
    d = json.loads(out)
    assert code == 0 and d["output"] == str(tmp_path / "rel")
    assert os.path.isfile(tmp_path / "rel" / "model.obj")


def test_render_mode_requires_preview_and_modes(tmp_path, capsys):
    p = make_project(str(tmp_path / "p"))
    code, out, _ = run(capsys, "build", p, "--mode", "render", "--json")
    d = json.loads(out)
    assert code == 0 and d["artifacts"]["preview"]["exists"]
    code, out, _ = run(capsys, "build", p, "--mode", "nope", "--json")
    assert code == 2 and json.loads(out)["error"]["code"] == "unknown_mode"


def test_stale_artifacts_do_not_count(tmp_path, capsys):
    p = make_project(str(tmp_path / "p"))
    assert run(capsys, "build", p, "--mode", "render", "--json")[0] == 0
    # break the generator: previous outputs remain on disk but must not count
    open(os.path.join(p, "generate.py"), "w").write("import sys; print('boom'); sys.exit(0)\n")
    code, out, _ = run(capsys, "build", p, "--mode", "render", "--json")
    d = json.loads(out)
    assert code == 1 and not d["ok"] and d["error"]["code"] == "missing_artifacts"
    assert sorted(d["missing"]) == ["metadata", "model", "preview"]


def test_failed_command_and_missing_executable(tmp_path, capsys):
    p = make_project(str(tmp_path / "p"))
    open(os.path.join(p, "generate.py"), "w").write("import sys; sys.exit(7)\n")
    code, out, _ = run(capsys, "build", p, "--json")
    d = json.loads(out)
    assert code == 1 and d["exit_status"] == 7 and d["error"]["code"] == "command_failed"
    write_manifest(str(tmp_path / "q"), MIN.replace('"x"', '"definitely-not-a-binary-xyz"'))
    code, out, _ = run(capsys, "build", str(tmp_path / "q"), "--json")
    d = json.loads(out)
    assert code == 1 and d["error"]["code"] == "command_failed_to_start"
    assert d["exit_status"] is None


def test_invalid_overrides(tmp_path, capsys):
    p = make_project(str(tmp_path / "p"))
    bad = tmp_path / "bad.json"
    bad.write_text("[1]")
    code, out, _ = run(capsys, "build", p, "--overrides", str(bad), "--json")
    assert code == 2 and json.loads(out)["error"]["code"] == "overrides_invalid"
    code, out, _ = run(capsys, "build", p, "--overrides", str(tmp_path / "none"), "--json")
    assert code == 2


def test_human_build_output(tmp_path, capsys):
    p = make_project(str(tmp_path / "p"))
    r = subprocess.run([sys.executable, "-m", "callform", "build", p],
                       capture_output=True, text=True, env=_env())
    assert r.returncode == 0 and "built Crate [preview]" in r.stdout
    assert "generator:" in r.stdout  # generator logs visible in human mode


def test_manifest_validation(tmp_path, capsys):
    cases = {
        "no_preview": '[build.render]\ncommand=["x"]\n[artifacts]\nmodel="m"\nmetadata="j"\n',
        "bad_cmd": '[build.preview]\ncommand="x y"\n[artifacts]\nmodel="m"\nmetadata="j"\n',
        "bad_version": '[project]\nversion=2\n' + MIN,
        "unknown_art": MIN + 'zzz = "q"\n',
    }
    for n, body in cases.items():
        write_manifest(str(tmp_path / n), body)
        code, out, _ = run(capsys, "inspect", str(tmp_path / n), "--json")
        assert code == 2, n


def test_module_and_installed_cli(tmp_path):
    p = make_project(str(tmp_path / "p"))
    r = subprocess.run([sys.executable, "-m", "callform", "build", p, "--json"],
                       capture_output=True, text=True, env=_env())
    assert r.returncode == 0 and json.loads(r.stdout)["ok"]
    assert "generator:" in r.stderr and "generator:" not in r.stdout
    exe = shutil.which("callform")
    if exe is None:
        pytest.skip("callform console script not installed")
    r = subprocess.run([exe, "inspect", p, "--json"], capture_output=True, text=True,
                       env=_env())
    assert r.returncode == 0 and json.loads(r.stdout)["name"] == "Crate"


def test_seeded_build(tmp_path, capsys):
    project = make_project(str(tmp_path / "seeded"))
    outdir = tmp_path / "out"

    def generate(*args):
        code, out, _ = run(capsys, "build", project, "--json", "--output", str(outdir),
                           "--seed", "0", *args)
        assert code == 0 and json.loads(out)["seed"] == 0
        meta = json.loads((outdir / "callform.json").read_text())
        assert meta["seed"] == 0
        return meta["params"]["crate[0]"], (outdir / "model.obj").read_text()

    params, model = generate()
    assert generate() == (params, model)
    ov = tmp_path / "wide.json"
    ov.write_text('{"crate[0]":{"width":3}}')
    wide, changed = generate("--overrides", str(ov))
    assert changed != model and "v 3 0 0" in changed
    assert wide["height"] == params["height"] and wide["depth"] == params["depth"]
