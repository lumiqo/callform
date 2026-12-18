---
name: callform-research
description: Collect and organize evidence for procedural Callform models before modeling.
---

# Research
- Establish the exact subject, variant, configuration and intended visual fidelity.
- Prefer primary technical documents, museum or manufacturer references, dimension tables, diagrams and photographs. Cite exact URLs and pages; record image credits and usage terms.
- Separate published measurements, derived values and estimates. Record units, coordinate conventions, uncertainty and conflicting sources.
- Identify visible components, proportions, materials, movable joints and connection frames relevant to the requested model.
- Save a reference pack under references/<slug>/ with README.md, dimensions.yaml, components.yaml, design-guide.md and useful images/sources.
- In dimensions.yaml tie each value to its source or derivation. Normalize to metres and degrees while retaining original units. Document the conversion to right-handed Z up, +X forward, +Y left.
- In components.yaml distinguish repeated instances from component types. Record candidate local port frames, axes and travel limits. In design-guide.md identify semantic controls, fixed dimensions and which changes require regeneration. See [assembly conventions](../../docs/assembly.md) for rigid components.
- Prioritize evidence useful to modeling over collecting large amounts of irrelevant material.
- Report gaps and assumptions explicitly.
- If the host workflow requires results.jsonl, use reference_files for reference inventories; the reserved files field may contain only actual attachments under the result directory's files/ subtree. Verify each listed attachment exists.
