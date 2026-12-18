---
name: callform-variation
description: Generate and compare meaningful parameter-only design variants and verify invariants.
---

# Variation
- Identify the intended design changes and explicitly list dimensions, parts or behavior that must remain invariant.
- Prefer a single generator with override JSON presets. If source changes are needed to expose a control, refactor a separate copy when appropriate; all final variants must use the same generator.
- Choose meaningful parameter values and verify valid ranges, including intermediate values when continuous motion is intended.
- Derive dependent dimensions and attachment geometry rather than blindly scaling the entire mesh. Preserve unrelated geometry where requested.
- Compare baseline and variants with numeric geometry/dimension checks, port alignment, joint limits and QA. Check for new visual defects and report pre-existing defects separately.
- Render comparable views using consistent camera, lighting and scale. Inspect the images.
- Save presets, GLBs, metadata, comparison results and reproduction commands.

## Reproduce a parameter change

Run `callform inspect PROJECT --json` to check modes and outputs. For the [crate fixture](../../examples/project/), run these commands from its directory with fresh output paths. Builds delete previously declared artifacts in the selected output directory.

```sh
callform build . --output build/base --json
printf '%s\n' '{"crate[0]":{"width":1.5}}' > wide.json
callform build . --overrides wide.json --output build/wide --json
```

Read exact paths and parameter names from baseline metadata under `params`. Use stable IDs where available, e.g. `rover[0]/wheel#l`. Pass the mapping directly without an outer overrides key. Verify `value` and `overridden` in each resulting parameter record. A successful build alone cannot confirm that a path matched. In this example width should change from 1 to 1.5 while depth and height remain 1. Use `--mode render` when declared and inspect the actual artifact type. The fixture produces a text preview.
