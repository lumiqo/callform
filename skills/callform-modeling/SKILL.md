---
name: callform-modeling
description: Create procedural parametric Callform models, generators and build manifests, including projects that use Blender.
---

# Modeling

1. Read the reference pack and check the installed SDK. From this skill's real directory, see [the API](../../README.md), [rover parts](../../examples/rover.py) and [a runnable project](../../examples/project/). Use callform-research for missing evidence.
2. Define reusable `@part` functions. Give repeated calls meaningful stable IDs such as `wheel(_id="left")`. Declare a few semantic controls inside the owning part with `param("radius", 0.15, "float", min=0.01, unit="m")`. Derive dependent dimensions from the returned value.
3. Declare local attachment frames with `port`. For `joint`, identify the owning instance paths and express the axis in the parent port frame. Procedural joints describe intent. For rigid components with forward kinematics, follow [the assembly format](../../docs/assembly.md).
4. Read an unwrapped JSON object mapping paths to parameter dictionaries. Call the root part inside `with callform.build(overrides=overrides) as build:` and write `build.to_json(indent=2)` to the metadata artifact. The generator also writes the model. Follow the separate [geometry checklist](geometry.md).
5. Pin the tested SDK revision for reproduction. With the plugin on PATH, `callform-python` runs scripts against its bundled SDK. Check that any separate renderer interpreter can import the same SDK.
6. Create [callform.toml](../../docs/cli.md) with project version 1, a preview command array taking `{overrides}` and `{output}`, and output-relative model and metadata paths. Add render mode and a preview artifact for rendered deliverables.

Run `callform discover . --json` and check both projects and errors. Inspect the selected project with `callform inspect PROJECT --json`. Test preview and each declared render mode with separate output directories. Use callform-variation for a baseline and at least two meaningful presets unless directed otherwise.

Deliver source, manifest, presets, model (usually GLB), Callform JSON, previews, QA and timings in the requested directory or the project's examples tree. Include reproduction commands, assumptions, accepted warnings and limitations in a README. Respect repository LFS rules and preserve unrelated models.
