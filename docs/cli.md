# Callform projects and CLI

The `callform` command (also `python -m callform`) discovers, inspects and builds
procedural modeling projects through a manifest. It does not depend on Blender; the
generator named in the manifest does whatever work is needed.

## Manifest v1: `callform.toml`

```toml
[project]
name = "Mars Rover"     # optional; default: directory name
version = 1             # manifest schema version, must be 1

[build.preview]         # required: the default mode
command = ["blender", "-b", "--python", "generate.py", "--", "--overrides", "{overrides}", "--out", "{output}", "--no-render"]
# cwd = "."             # optional, relative to the manifest dir (default ".")
# required = ["model", "metadata"]   # optional override

[build.render]          # any number of further named modes
command = ["blender", "-b", "--python", "generate.py", "--", "--overrides", "{overrides}", "--out", "{output}"]

[artifacts]             # paths relative to the output directory
model = "rover.glb"     # optional: omit for a composition without its own GLB
metadata = "callform.json"  # required
preview = "preview.png" # optional
```

- `command` is an argv array (no shell). `{overrides}` and `{output}` are replaced, as
  substrings of any argv entry, by **absolute** paths.
- cwd defaults to the manifest directory. Spaces in paths are fine.
- **Overrides** file: a JSON object mapping node path to `{param: value}`, i.e. the SDK
  `callform.build(overrides=...)` format, unwrapped. Without `--overrides` the CLI writes
  `{}` to `<output>/overrides.json` and passes that.
- **Output directory**: `--output DIR`, else `<manifest dir>/build/<mode>`.
- **Artifact requirements per mode**: `preview` requires `metadata` and, if declared, `model`
  (`preview` image optional). Every other mode requires `model`, `metadata` and `preview`
  by default. Set `required = [...]` in the mode to override (must include metadata and
  any declared model, and only name declared artifacts).
- The generator must read overrides, and write metadata (Callform `Build.to_json()`, or
  `component.json` for components) and any declared model to the artifact paths.

A runnable Blender-free fixture is in `examples/project/`.

## Seeded variations

```sh
callform build examples/project --seed 42 --output build/sample
printf '%s\n' '{"crate[0]":{"width":3}}' > build/wide.json
callform build examples/project --seed 42 --overrides build/wide.json --output build/wide
```

Both crates have the same depth and height. The CLI passes the integer seed
to the generator through `CALLFORM_SEED`. The SDK reads this environment variable
unless the generator supplies an explicit integer to `build(seed=...)`.
Only parameters with a `sample` callback vary. Check the generator's metadata
for the effective seed and the sampled values. External generators must support
this convention themselves.

## Commands

```
callform discover [ROOT] [--json]
callform inspect [PROJECT] [--json]          # PROJECT: directory or manifest path
callform build [PROJECT] [--mode preview] [--overrides FILE] [--output DIR] [--json]
```

`discover` walks ROOT (default `.`) recursively in sorted order, finds nested/multiple
manifests, skips `.git .hg .svn node_modules .venv venv __pycache__ .tox dist
site-packages *.egg-info` and caches, never builds, and reports malformed manifests in
`errors` while still returning valid projects.

`build` first deletes every declared artifact in the output directory (other files are
left alone), so a stale artifact can never satisfy the required check. Success needs
exit status 0 **and** all required artifacts present afterwards.

In `--json` mode stdout contains exactly one JSON document; generator stdout is routed to
stderr. In human mode generator output goes to stdout.

## Exit codes

| code | meaning |
|---|---|
| 0 | success |
| 1 | build ran/was attempted but failed: nonzero exit, could not start, or required artifacts missing |
| 2 | usage or input error: bad arguments, manifest not found/invalid, unknown mode, bad overrides, bad root |

## JSON (schema 1)

Every document has `schema: 1` and `ok`. Failures before work starts (exit 2):

```json
{"schema": 1, "ok": false, "error": {"code": "manifest_invalid", "message": "...", "path": "..."}}
```
Codes: `manifest_not_found`, `manifest_unreadable`, `manifest_invalid`, `root_not_found`,
`unknown_mode`, `overrides_invalid`.

**discover**: `{schema, ok, root, projects: [project...], errors: [{code, message, path}]}`

**project** (discover/inspect): `{name, version, manifest, project_dir, default_mode,
modes: {mode: {command, cwd, required, output}}}`. `inspect` adds to each mode
`artifacts: {model|metadata|preview: {path, exists}}` (against the mode's default
output) plus `schema`, `ok`.

**build**: `{schema, ok, project, manifest, mode, command (expanded argv), cwd, output,
overrides, exit_status (null if not started), duration_seconds, artifacts: {name: {path,
exists}}, required, missing, error}` where `error` is null or `{code, message}` with code
`command_failed`, `command_failed_to_start` or `missing_artifacts`.

## Electron integration

```js
const { execFile } = require("node:child_process");
const fs = require("node:fs/promises");

function callform(args) {
  return new Promise((resolve, reject) => {
    execFile("callform", [...args, "--json"], { maxBuffer: 64 << 20 },
      (err, stdout, stderr) => {
        let doc;
        try { doc = JSON.parse(stdout); } catch (e) { return reject(err || e); }
        resolve({ doc, stderr, code: err ? err.code : 0 });
      });
  });
}

const { doc: found } = await callform(["discover", workspaceDir]);
const manifest = found.projects[0].manifest;

await fs.writeFile(overridesPath, JSON.stringify({ "rover[0]/wheel#left0": { radius: 0.25 } }));
const { doc: res, stderr } = await callform(["build", manifest, "--overrides", overridesPath]);
if (!res.ok) throw new Error(res.error.message + "\n" + stderr);
const model = res.artifacts.model.path;           // load into viewer
const meta = JSON.parse(await fs.readFile(res.artifacts.metadata.path, "utf8"));
```
