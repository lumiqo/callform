---
name: callform-presentation
description: Produce reproducible comparison images and motion demonstrations of Callform assets.
---

# Presentation
- Read the model project, presets and requested story. Distinguish rigid joint animation from procedural parameter regeneration; use the mechanism that actually demonstrates the requested change.
- Use consistent camera, framing, lighting and scale for comparisons; label variants and changing parameters clearly.
- For parameter animation, evaluate the generator at the required parameter values, including intermediate states; do not substitute whole-object scaling for a semantic geometry change.
- Use available rendering, animation and video tools, including Blender skills where applicable. Choose practical resolution, frame rate and duration based on the task and available resources.
- Inspect representative frames and the final output; verify duration, resolution, frame rate and visible transitions. Report any playback or inspection limitations.
- Deliver images/video, reproducible scripts, parameter timeline and actual render settings. Follow LFS conventions.

## Choosing the motion mechanism

- For rigid motion, procedural `joint` metadata alone does not move parts. With an [assembly](../../docs/assembly.md), build declared components and validate with `callform assembly build` and `callform assembly validate` from its directory. Evaluate forward kinematics per pose with `callform.assembly.solve(assembly, ports, values)`. Apply the transforms in the renderer's coordinates. `callform assembly export --output pose.glb` writes a static scene.
- For regenerated frames, use callform-variation presets and a distinct output directory per sample. Inspect available modes before choosing render. A preview build may only produce model and metadata. Record frame number, time, input values and artifact path together so individual frames can be reproduced.
