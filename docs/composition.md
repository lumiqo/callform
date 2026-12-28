# Composite components

A component can own a GLB, child instances, or both. Every component has an
implicit local origin. Place it as scenery, connect it to a joint, or use it
as a parent for other instances. All three uses share the same definition.

## A moving bridge

Start with two existing component directories under the current directory.
The deck's origin is its hinge, with local +Z along the hinge axis. The box
has a fixed port named `base`. Distances are metres and angles are degrees.

```python
from callform.assembly import Component

deck = Component.load("deck")
box = Component.load("box")
bridge = Component("bridge")
leaf = bridge.attach(deck, id="deck", joint="revolute", joint_id="lift",
                     limits={"angle": {"min": 0, "max": 90}})
bridge.expose_port("road", leaf.port("surface"))
bridge.write("bridge")

city = Component("city")
a = city.place(bridge, id="east", position=(10, 0, 0), scale=2)
city.place(bridge, id="west", joint_values={"lift": {"angle": 15}})
city.place(box, id="cargo", parent=a.port("road"), position=(2, 0, 0),
           anchor="base", inherit_scale=False)
city.write("city")
city.export("closed.glb")

pose = city.pose()
pose.set_joint("east/lift", angle=45)
print(pose.world_port("base", "cargo").position)
pose.export("preview.glb")
pose.apply()
city.write("city")
Component.load("city", root=".").export("open.glb")
```

The deck must publish a port named `surface`. To work directly in deck
coordinates use `parent=a.instance("deck")`. The city owns the cargo in
both cases. The GLB parents it to the moving deck. No physics is simulated.

## Files and references

Write children first. Each write saves one descriptor and references the
other descriptors on disk. After editing a shared child definition, save it
separately before reloading. A GLB-only leaf still writes component/1 when
its path fits that format. A composite writes [component/2](../src/callform/assembly/schemas/component-2.schema.json).
The new loader also accepts [assembly/1](assembly.md) files, mapping the
old root transform to a free placement. Build the legacy assets first.
The legacy assembly CLI and FK functions retain their original input format.

Paths are relative to each descriptor, using forward slashes. Version 2
allows sibling paths such as `../deck/component.json`. For loading, the
nearest enclosing `callform.toml` sets the project root, defaulting to the
entry file's directory. Pass `root=` or CLI `--root` to select a common
ancestor explicitly. Resolved paths, including symlink targets, must stay
inside it. Reference cycles and transform cycles are errors.

```json
{
  "schema": "callform.component/2",
  "id": "bridge",
  "components": {"deck": {"descriptor": "../deck/component.json"}},
  "instances": {"deck": {"component": "deck"}},
  "joints": [{
    "id": "lift", "type": "revolute",
    "parent": {"instance": "$self"},
    "child": {"instance": "deck"}
  }],
  "ports": {"road": {"source": {"instance": "deck", "port": "surface"}}}
}
```

## Placement and evaluation

* Each instance has exactly one transform or one incoming joint. An empty
  transform means identity. Use the existing joint types, DOFs, limits and
  constraint semantics. Constraints never drive transforms.
* A parent endpoint names `$self` (the default), a sibling, or a path into
  another instance, optionally with a port. Paths descend from the owning
  definition, using slash-separated IDs. Child joint endpoints are direct
  children. Use `component.port_ref("hinge")` for a port on the owner.
* Free placements support position and one of yaw (Z), euler_deg (XYZ)
  or quaternion (xyzw). JSON stores a quaternion. Positive uniform scale
  defaults to 1. The world transform is parent frame times placement times
  inverse anchor. The local origin is the default anchor. Only fixed ports
  can be anchors or child joint ports. Published source ports track motion
  and can serve as parent frames.
* Scale multiplies down the transform hierarchy, including linear joint
  motion. With `inherit_scale=False`, the parent still scales the placement
  position. Only the explicit local scale affects the object's size and
  anchor offset. GLB export compensates in the local node scale.
* Joint values resolve per DOF from initial values, instance overrides
  (outermost wins), then pose overrides. A pose evaluates on demand.
  Applying it updates the owning definition's defaults and clears the pose.
  Rewriting the descriptor persists those changes. GLB export captures
  one static pose and shares meshes for repeated model paths.
* Use `component.validate()` for in-memory evaluation and `Component.load()`
  for recursive file validation. Both raise on failure. For many lookups
  reuse `graph = pose.evaluate()`, then `graph.world["east/deck"]` or
  `graph.port("east", "road")`.

```sh
callform component validate city --root .
callform component tree city --root .
callform component inspect city --root . --joints
callform component inspect city --root . --ports
callform component export city --root . -o city.glb
```
