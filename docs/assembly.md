# Rigid assemblies: `callform.assembly/1`

Portable, normative format for assemblies of rigid components, plus a small Python SDK,
CLI and reference forward kinematics. A consumer (e.g. a Godot loader) needs only this
document, the JSON files, the GLBs and `tests/fixtures/assembly_golden.json`; no Python.

Out of scope: arbitrary expressions/scripts, collision, physics, IK, automatic joint
coupling, constraint solving. The AI conversion of modeling code into components is future work.

## 1. Files

| file | produced by | purpose |
|---|---|---|
| `component.json` (`callform.component/1`) | component build | id, variant, GLB path, named port frames |
| `<component>.glb` | component build (user/backend code) | geometry |
| `assembly.json` (`callform.assembly/1`) | authored directly by AI/users | instances, root, joints, constraints |

JSON Schemas (structural only, draft 2020-12): `src/callform/assembly/schemas/`.
Semantic rules (below) are enforced by `callform assembly validate`. All paths are
relative POSIX paths (no `..`, no absolute, no backslash), relative to the file that
contains them. Unknown keys are errors. Ids match `^[A-Za-z0-9_][A-Za-z0-9_.-]*$`.

## 2. Conventions

- **Callform coordinates** (inherited from `callform.Frame`): right-handed, **Z up, +X forward**
  (so +Y is left), metres, degrees, quaternions `[x, y, z, w]` (Hamilton, w last). A frame is
  `{"position": [x,y,z], "quaternion": [x,y,z,w]}`; both optional (default origin/identity);
  the quaternion must be non-zero and is normalised on load. A frame's local axes are the
  columns of its rotation matrix. Transforms are 4x4 column-vector matrices `T = [R p; 0 1]`
  composed by left-multiplication (`parent * child`). Euler angles (spherical/free joint
  DOFs, `Frame.from_euler`) are XYZ about fixed axes, i.e. `R = Rz(rz) * Ry(ry) * Rx(rx)`.
- **Ports** are named frames in a component's local coordinates, listed in `component.json`.
- **GLB coordinates.** glTF is right-handed, Y up. Geometry in a component's GLB is the
  Callform-local geometry converted with `(x, y, z)_glTF = (x, z, -y)` (this is the standard
  Z-up to Y-up conversion, e.g. Blender's glTF exporter "+Y Up"). It is a proper rotation `G`
  (det +1). The GLB origin is the component's local origin. Every transform in the JSON files is in
  Callform coordinates; to apply it to the GLB scene convert it: `p_g = G p`,
  `R_g = G R G^-1`; for quaternions `q_g = (vx, vz, -vy, w)` where `(vx, vy, vz)` is the vector part.
  Equivalently: in a glTF-coordinate scene, the world transform of instance `i` is
  `G * W_i * G^-1`, and the mesh needs no further correction.
- **Godot.** Godot's glTF importer keeps glTF axes (Y up, right-handed), so use the glTF
  conversion above verbatim for node transforms of imported GLBs. Callform "forward" (+X)
  then appears as Godot +X. To make it face Godot's forward (-Z), optionally wrap the whole
  assembly in a root transform of +90 degrees about Y (`+X -> -Z`). Godot `Quaternion` is
  also `(x, y, z, w)`; Godot angle APIs use radians, the format uses degrees.

## 3. component.json

```json
{"schema": "callform.component/1", "id": "wheel", "variant": "large",
 "units": {"length": "m", "angle": "deg"}, "model": "wheel.glb",
 "ports": {"hub": {"position": [0,0,0], "quaternion": [0,0,0,1]}}}
```
`model` is relative to `component.json`. `variant` is informational (see 7).

**Component metadata.** Pass an optional JSON object as
`assembly.component("wheel", extras={"my-plugin": {"seed": 42}})` or use the same
keyword with `Component`. Use a plugin name as the outer key to avoid collisions.
Callform stores this object in `component.json` without interpreting it or copying
it into the assembly GLB. Omission or Python `None` leaves the field out.
Older validators reject `extras` as an unknown key, so update readers before enabling it.
Other top-level keys still follow the strict schema.

**Port `kind`** (optional): a port may carry `"kind": "<non-empty string>"`, e.g.
`"ports": {"hub": {"position": [0,0,0], "kind": "axle-8mm"}}`. `validate` reports
`port_kind_mismatch` when **both** ports of a joint or constraint declare a kind and the kinds
are not exactly equal (case-sensitive string equality). If either side has no `kind` (or an
endpoint names no port) nothing is checked, so existing untyped components keep working.
`kind` is only a user-defined compatibility label: it is **not** a guarantee of physical fit
(dimensions, tolerances, orientation or clearance are not examined). Left/right mirrored parts
remain separate, explicit component variants; there are no mirror transforms.

## 4. assembly.json

```json
{"schema": "callform.assembly/1", "name": "rover",
 "components": {"wheel": {"model": "build/wheel/wheel.glb", "descriptor": "build/wheel/component.json",
                          "build": {"manifest": "components/wheel/callform.toml", "variant": "preview", "output": "build/wheel"}}},
 "instances": {"wheel_fl": {"component": "wheel"}, "wheel_fr": {"component": "wheel"}},
 "root": "chassis",
 "root_transform": {"position": [0,0,0], "quaternion": [0,0,0,1]},
 "joints": [{"id": "drive_fl", "type": "revolute",
             "parent": {"instance": "chassis", "port": "wheel_fl"},
             "child": {"instance": "wheel_fl", "port": "hub"},
             "limits": {"angle": {"min": -90, "max": 90}}, "initial": {"angle": 0}}],
 "constraints": []}
```

- `components`: key -> `{model, descriptor, build?}`. `model` (GLB) and `descriptor` must exist
  and the descriptor's `model` must resolve to the same file. `build` is an optional,
  non-normative hint for the CLI (manifest path, variant = build mode name, output dir); loaders ignore it.
- `instances`: id -> `{component}`. Many instances may reference one component key.
- `root`: instance placed at `root_transform` (default identity) in world space.
- `joints`: the **transform tree**. Every non-root instance is the `child` of exactly one
  joint; the root is the child of none; all instances must be reachable from the root.
- `constraints`: extra **constraint-only edges** (same fields as a joint except `initial`).
  They describe closed-loop connections and are **never used to compute transforms**; a
  runtime may use them for its own solver. Ensuring loop consistency and avoiding
  interference/collision is the caller's responsibility; nothing is solved here.
- Endpoint `{instance, port?}`: `port` names a port of the instance's component; if omitted the
  instance's origin frame (identity) is used.

## 5. Joints

For a joint with parent endpoint frame `P` (port frame in parent-instance local coordinates),
child endpoint frame `C` (in child-instance local coordinates) and motion transform `M(q)` expressed
in the joint frame:

```
W_child = W_parent * P * M(q) * inverse(C)
```

**Port mating convention:** at zero motion (`M = identity`) the parent port frame and the
child port frame coincide in world space. The joint frame is the parent port frame; all axes
below are its local axes, so there is no separate axis field: orient the port to orient the axis.

| type | DOFs (order, unit) | `M(q)` |
|---|---|---|
| `fixed` | none | identity |
| `revolute` | `angle` deg | `Rz(angle)` |
| `prismatic` | `offset` m | `Tz(offset)` |
| `cylindrical` | `angle` deg, `offset` m | `Rz(angle) * Tz(offset)` |
| `spherical` | `rx, ry, rz` deg | `Rz(rz) * Ry(ry) * Rx(rx)` |
| `universal` | `rx, ry` deg | `Rx(rx) * Ry(ry)` (Y axis is the one carried by the X rotation) |
| `planar` | `x, y` m, `angle` deg | `Tx(x) * Ty(y) * Rz(angle)` (plane = joint XY, normal Z) |
| `helical` | `angle` deg | `Rz(angle) * Tz(h * pitch * angle / 360)` |
| `free` | `x, y, z` m, `rx, ry, rz` deg | `T(x,y,z) * Rz(rz) * Ry(ry) * Rx(rx)` |

Rotations are right-handed (positive angle = counter-clockwise looking down the axis toward
the origin). Helical joints require `pitch` > 0 (metres per full revolution) and optional
`handedness` `"right"` (default; positive angle advances along +Z) or `"left"` (`h = -1`,
advances along -Z); `pitch`/`handedness` are invalid for other types.

**Values.** `initial` maps DOF name -> number (default 0 for omitted DOFs); naming a DOF the
type doesn't have is an error. A runtime may later set values per DOF; they are checked
against `limits` the same way.

**Limits.** `limits` maps DOF name -> `{"min": n|null, "max": n|null}` or `null`. A missing
DOF, `null`, or a `null` bound means unbounded on that side; a rotational DOF with no
limits is **continuous rotation** (e.g. wheel axles). `min <= max` is required and `initial` must lie
within limits. Limits are per DOF: the three spherical (and free) angle limits are
independent, a simplified model, **not** a physical cone/swing-twist limit.

## 6. Reference implementation and golden tests

`src/callform/assembly/fk.py` is a stdlib-only forward-kinematics implementation
(`solve(assembly, ports, values=None)`; `to_gltf(matrix)`). `tests/fixtures/assembly_golden.json`
contains self-contained cases (assembly + inline component ports + optional runtime `values`)
and expected world transforms (4x4 `matrix` and `callform`/`gltf` position + quaternion,
compare quaternions up to sign) for all nine joint types with non-trivial port frames, a chain with
a constraint-only closing edge, a left-handed helix and a `root_transform`. Re-implementations
(e.g. GDScript) must match within `tolerance`. Regenerate with
`python tests/fixtures/make_assembly_golden.py`.

A loader: parse `assembly.json`, load each `descriptor` for ports and the GLB for geometry,
create one node per instance (GLB scene instanced per instance), then walk `joints` from the
root computing `W_child` as above and convert to the target coordinate system.

## 7. SDK, build and CLI

```python
from callform import assembly
c = assembly.component("wheel", "large")      # (id, variant); registered, duplicates raise
c.port("hub", (0, 0, 0), euler_deg=(0, 0, 0)) # or quaternion=(x, y, z, w)
# ... user/backend code writes wheel.glb into OUT ...
c.write(OUT, "wheel.glb")                     # writes OUT/component.json
```

A component is an ordinary Callform project (`callform.toml`, see cli.md): `model` = GLB,
`metadata` = `component.json`, command writes both into `{output}`. **Variants** are explicit:
variant = build mode name (`preview` is the required default; give other modes
`required = ["model", "metadata"]`), and each variant is referenced as its own `components`
key in `assembly.json` (no automatic deduplication or dependency analysis). A component
builds independently with explicit output path: `callform build components/wheel --mode large --output DIR`.

```
callform assembly list     [ASSEMBLY] [--json]
callform assembly validate [ASSEMBLY] [--json]
callform assembly build    [ASSEMBLY] [--component ID ...] [--json]
callform assembly export   [ASSEMBLY] --output FILE [--json]
```
`ASSEMBLY` is `assembly.json` or a directory containing it (default `.`). `build` builds all
components that have a `build` entry, or only the selected ones, into their declared
`output` directories. `validate` checks schema/unknown keys, references (components, instances,
ports), transform tree, DOF names/defaults/limits, helical params, and that model + descriptor
files exist and agree. Exit codes: 0 ok; 1 validation issues or build failure; 2 usage/input
error (assembly missing/unparsable, unknown or buildless component).
JSON: `list` -> `{schema, ok, assembly, name, root, components: [{id, model:{path,exists},
descriptor:{path,exists}, build, instances}], instances, joints, constraints}`; `validate` ->
`{schema, ok, assembly, issues: [{code, message, path}]}` (`path` is a JSON pointer);
`build` -> `{schema, ok, assembly, builds: [per-component build result as in cli.md + component, variant]}`.
Errors: `{schema, ok: false, error: {code, message}}`.

### GLB export

`callform assembly export` writes one static GLB (stdlib only, no Blender;
`callform.assembly.export_assembly` / `build_gltf` in Python). The assembly is validated first
(exit 1, error `assembly_invalid` on issues; also `glb_invalid`, `glb_external_data` for component
GLBs with external buffers/images), then posed at the joints' `initial` values (default 0), using
the FK and coordinate conventions above:

- one glTF **node per instance**, `name` = instance id, `extras` = `{instance, component}`;
  nodes are nested like the joint tree (child local transform = `P * M(q) * inverse(C)` converted
  to glTF axes; the root carries `root_transform`), wrapped in one scene node named after the assembly.
  Component geometry nodes are cloned below the instance node and are not baked/re-transformed.
- **shared meshes**: each component's meshes/accessors are copied once; every instance of the
  component references the same glTF mesh indices.
- materials, samplers, textures and embedded images are deduplicated by content; embedded textures
  (GLB bufferView or `data:` URIs) are preserved and texture indices remapped. Skins, cameras
  and animations of the inputs are dropped; nothing animated, physical or collision-related is written.
- `constraints` are ignored for transforms, as in FK.

## 8. Example

`examples/assembly/`: rover with four wheels (`wheel` x2 and `wheel_large` x2 variants of one
generator, shared per component) and a pan / tilt / extend chain (revolute -> revolute -> prismatic) built
from tilted ports. `cd examples/assembly && callform assembly build && callform assembly validate`.
Generators there (`gen_component.py`, `glb.py`) are example backend code writing GLBs in pure Python.

## 9. Limitations

Spherical/free use Euler angles (gimbal lock; no quaternion values yet); spherical limits are
per-angle; the build hint's variant is a build-mode name; no runtime solver, collision or
interference checks; `validate` does not check GLB contents; export does not inline external GLB resources, solve constraints or write animation.
