"""Component generator for the rover example (backend code; no Blender needed).

Usage: gen_component.py --component NAME --variant VARIANT --out DIR
Writes <DIR>/<NAME>.glb and <DIR>/component.json.
"""
import argparse
import os
import sys

from callform import assembly

import glb

# name -> (variant -> builder). Each builder returns (mesh, color, ports(component)).


def chassis(c, variant):
    for side, y in (("l", 0.3), ("r", -0.3)):
        for end, x in (("f", 0.3), ("r", -0.3)):
            c.port("wheel_%s%s" % (end, side), (x, y, -0.05), euler_deg=(-90, 0, 0))
    c.port("mast", (0.2, 0, 0.1))
    return glb.box(-0.4, 0.4, -0.25, 0.25, -0.1, 0.1), (0.2, 0.4, 0.8, 1)


def wheel(c, variant):
    c.port("hub")
    r = {"preview": 0.15, "large": 0.2}[variant]
    return glb.cylinder(r, -0.05, 0.05), (0.1, 0.1, 0.1, 1)


def turret(c, variant):
    c.port("base")
    c.port("boom_pivot", (0, 0, 0.12), euler_deg=(90, 0, 0))
    return glb.cylinder(0.08, 0.0, 0.12), (0.8, 0.6, 0.1, 1)


def boom(c, variant):
    c.port("pivot", (0, 0, 0), euler_deg=(90, 0, 0))
    c.port("tip", (0.5, 0, 0), euler_deg=(0, 90, 0))
    return glb.box(0, 0.5, -0.02, 0.02, -0.02, 0.02), (0.6, 0.6, 0.6, 1)


def probe(c, variant):
    c.port("base", (0, 0, 0), euler_deg=(0, 90, 0))
    return glb.box(0, 0.3, -0.01, 0.01, -0.01, 0.01), (0.9, 0.2, 0.2, 1)


BUILDERS = {"chassis": chassis, "wheel": wheel, "turret": turret, "boom": boom, "probe": probe}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--component", required=True, choices=sorted(BUILDERS))
    ap.add_argument("--variant", default="preview")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    c = assembly.component(a.component, a.variant)
    mesh, color = BUILDERS[a.component](c, a.variant)
    os.makedirs(a.out, exist_ok=True)
    model = a.component + ".glb"
    glb.write_glb(os.path.join(a.out, model), mesh, color, a.component)
    c.write(a.out, model)


if __name__ == "__main__":
    sys.exit(main())
