"""Blender-free generator fixture for the callform CLI.

Usage: generate.py --overrides FILE --out DIR [--render]
Consumes an SDK overrides mapping (path -> {param: value}), runs a Callform
build, writes callform.json (metadata) and model.obj (a box sized by params);
with --render also writes preview.txt.
"""
import argparse
import json
import os
import sys

import callform
from callform import part, param


@part
def crate():
    w = param("width", 1.0, "float", min=0.1, sample=lambda rng: rng.uniform(0.5, 2.0))
    d = param("depth", 1.0, "float", min=0.1, sample=lambda rng: rng.uniform(0.5, 2.0))
    h = param("height", 1.0, "float", min=0.1, sample=lambda rng: rng.uniform(0.5, 2.0))
    return w, d, h


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--overrides", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--render", action="store_true")
    a = ap.parse_args()
    with open(a.overrides, encoding="utf-8") as f:
        overrides = json.load(f)
    print("generator: %d override path(s)" % len(overrides))
    with callform.build(overrides=overrides) as b:
        w, d, h = crate()
    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "callform.json"), "w", encoding="utf-8") as f:
        f.write(b.to_json(indent=2))
    verts = [(x * w, y * d, z * h) for x in (0, 1) for y in (0, 1) for z in (0, 1)]
    with open(os.path.join(a.out, "model.obj"), "w", encoding="utf-8") as f:
        for v in verts:
            f.write("v %g %g %g\n" % v)
    if a.render:
        with open(os.path.join(a.out, "preview.txt"), "w", encoding="utf-8") as f:
            f.write("box %gx%gx%g\n" % (w, d, h))


if __name__ == "__main__":
    sys.exit(main())
