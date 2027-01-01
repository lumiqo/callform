# Callform

Semantic, overridable Python function trees for procedural modeling. Models are
ordinary Python functions; Callform records the runtime **call tree**, the
**params** they declare, **ports** and **joints**, and exports it all as JSON for
a future IDE. The core has no dependencies and no Blender coupling.

```
pip install -e .[test] && pytest
python examples/run_rover.py
```

## API

```python
import callform
from callform import part, param, port, joint, output

@part(kind="wheel")
def wheel(radius_default=0.15):
    r = param("radius", radius_default, "float", min=0.01, unit="m")
    port("hub", (0, 0, 0), euler_deg=(90, 0, 0))
    output("bounds", {"r": r}, semantic="bounding_cylinder")
    return r

@part
def rover():
    for side in ("l", "r"):
        wheel(_id=side)          # stable instance id -> path "rover[0]/wheel#l"
    wheel()                      # indexed          -> "rover[0]/wheel[0]"

with callform.build(
    overrides={"rover[0]/wheel#l": {"radius": 0.3}},       # per-path param values
    replacements={"rover[0]/wheel#r": spiked_wheel},       # per-instance function swap
) as b:
    rover()
b.to_json(indent=2)
```

Outside `callform.build()` everything is a plain function call: `param` returns its
(coerced) default, `port`/`output`/`joint` are no-ops.

### Instance paths
Each call is a node; path = parent path + `/` + segment. Segment is `name[i]`, where
`i` is the 0-based count of earlier calls **to the same part name under the same parent**
(top-level calls are counted per build). Passing `_id="x"` to a call (consumed by
Callform, not passed to the function) gives the stable segment `name#x`, independent of
call order; duplicates raise `ValueError`. Indexed and id'd siblings count separately.
Override/replacement keys are exact paths or globs where `*` and `?` match (`[` is literal);
exact keys win over globs.

### Params
`param(name, default, type="float", *, choices, min, max, label, unit, description, ui, sample)`
types and returned Python values:

| type | value |
|---|---|
| float / int / bool / string / file | `float` / `int` / `bool` / `str` / `str` |
| enum | one of `choices` |
| color | tuple of 3–4 floats 0..1 (accepts `#rrggbb[aa]`) |
| position | 3-tuple |
| direction | normalised 3-tuple |
| rotation | Euler XYZ degrees (3-tuple) or quaternion (4-tuple) |
| scale | 3-tuple (scalar broadcasts) |
| transform | `Frame` or 4×4 nested list |
| vector | list of floats |

Each node records `{type, default, value, overridden, ...metadata}`. Overrides are
coerced and validated like defaults (min/max, enum choices).

### Reproducible variations

```python
@part
def tire():
    return param("radius", 0.15, min=0.1, sample=lambda rng: rng.uniform(0.12, 0.2))

with callform.build(seed=42) as run:
    radius = tire(_id="front")

with callform.build(overrides=run.to_overrides()):
    assert tire(_id="front") == radius
```

An explicit override wins. Otherwise a seeded build calls each declared sampler
with a private `random.Random` derived from the integer seed, instance path and
parameter name. Use that generator for all draws. Adding another parameter or
overriding a sibling leaves the other streams unchanged. Use stable `_id` values
when reordering parts. To share a dimension across tires, sample it once on
their parent and pass it down.

Without a seed or sampler, the default applies. Samples undergo the same checks
as overrides. Metadata records the build seed when present and a `sampled` flag
on parameters with samplers. For replay with the same model, `to_overrides()`
captures all declared parameter values as a Python mapping, including native
values such as `Frame`. It does not capture replacements or external randomness.

### Replacement and scope
A replacement (a part or plain function) runs **in place of the original body, inside the
original node**: same path, same args, so its params, ports and child calls get the
original instance scope (and per-path overrides keep applying). The node records
`replaced_by`. No source is edited. Exceptions propagate, are recorded on the node
(`error`) and the call stack is always unwound.

### Kinds and candidates
`@part(kind="wheel")` registers the function by kind (default kind `"part"`).
`callform.find_candidates(kind, *args, **kwargs)` or `build.candidates(path)` list
registered parts of that kind whose `inspect.signature` can bind the actual call
arguments. This is only *potential* compatibility: types and behaviour are not checked.

### Ports, joints, conventions
Right-handed, Z up, +X forward, metres, degrees at the API, quaternions `(x,y,z,w)`.
`port(name, position, orientation=None, euler_deg=None)` declares a full frame
(`Frame`: position + quaternion; exported with rotation axes) in the **owning part's
local coordinates**. `joint(name, type, parent_port, child_port, axis, limits, spring,
damping, parent, child)` supports `fixed|revolute|prismatic|spherical`; `parent`/`child`
are the instance paths that own the ports. Limits: degrees (revolute), metres
(prismatic), cone half-angle (spherical); `axis` is in the parent port frame. Joints
are metadata only; no physics runs, and port frames are not composed into world
transforms (yet).

### Export
`build.to_dict()` / `to_json()`: `tree` (nested nodes with args, params, outputs, ports,
joints, `replaced_by`, `error`), flat `params`/`ports`/`joints` maps keyed by path,
`registry`, and `conventions`. Non-JSON values are exported via `repr`.

## Projects and CLI
Projects declare how to build via `callform.toml`; `callform discover|inspect|build` (or `python -m callform`) drive them without Blender. See [docs/cli.md](docs/cli.md).

## Rigid assemblies
`callform.assembly` (SDK) and `callform assembly list|build|validate|export`: portable `assembly.json` + `component.json` + GLB format with nine joint types and a stdlib-only reference FK and static GLB export (`callform assembly export --output FILE`). See [docs/assembly.md](docs/assembly.md) and `examples/assembly/`.

## Composite components
Use `Component.place()` and `attach()` together for nested scenes and articulated assemblies. [Composite components](docs/composition.md) covers moving parents, anchors, scale, poses and the `callform component` CLI.

## Agent Plugin

The [Agent Plugin Composer](https://github.com/lumiqo/agent-plugin-composer)
package exposes four skills under `skills/` for research, modeling, variation
and presentation. From this checkout on Linux with APC and Python 3.11+ on PATH
(Python 3.9–3.10 also needs `tomli`), run the following smoke test.

```sh
work=$(mktemp -d)
apc build --no-image --dest "$work/plugins" .
root=$(apc path --build --dest "$work/plugins" github.com/lumiqo/callform)
export PATH="$root/bin:$PATH"
ls "$root/skills"
callform-python -c 'import callform; print(callform.__file__)'
callform discover examples/project --json
callform build examples/project --mode render --output "$work/render"
```

For a fork, change `repo` in `.lumiqo/apc.yaml` or use the path printed by build.
Keep the whole installed root together. Resolve skill symlinks before following
relative SDK links. The wrappers add the packaged `src` to PYTHONPATH for
their process and children, including project commands that inherit the environment.
Use `callform-python` for standalone generators. Isolated interpreters such as
Blender's may require separate SDK setup.

The package declares no image, so it runs on a host or on top of any image with
Python 3.11+. For example, run
`apc build --no-host --base python:3.12-slim --tag callform:dev .`. APC adds
`/opt/plugin/bin` to the image PATH. To compose with other plugins, add
`github.com/lumiqo/callform` to the root APC dependencies as a `repo` entry.
Callform installs no harness, Blender or geometry plugin.

## Design notes / limitations
- Context is a `contextvar`; builds are not shared between threads unless context is copied.
- Param names are unique per node; params must be declared during the part's execution.
- Sibling indices depend on call order; use `_id` where stability matters.
- Parts of equal name from different modules share path segments (path uses the part name).
- Registry is process-global; candidates are keyed by module+qualname.
- The modeling API does no world-transform composition (see `callform.assembly` for rigid assemblies), has no mesh/Blender backend and no physics.
