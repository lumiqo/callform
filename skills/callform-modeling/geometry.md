# Geometry review

- Start with silhouette and sourced proportions. Add procedural detail and materials after checking scale. Avoid importing finished meshes for procedural modeling tasks.
- Derive mounting surfaces and attachment frames together. Compare mating ports in a common frame and inspect clearance at joint limits.
- Check exported GLB node names against the intended part mapping, origins and axis conversion. For assembly components use the local origin and convert Callform (x, y, z) to glTF (x, z, -y) once.
- Render multiple views, inspect the images and iterate. Use available backend tools such as Blender asset QA when applicable. Record defects and explain accepted warnings.
