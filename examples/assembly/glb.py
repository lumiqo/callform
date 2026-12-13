"""Tiny dependency-free GLB writer + primitives for the example (user/backend code, not SDK)."""
import json
import math
import struct


def to_gltf_xyz(p):
    """Callform (Z up, +X fwd) -> glTF (Y up): (x, y, z) -> (x, z, -y)."""
    return (p[0], p[2], -p[1])


def box(x0, x1, y0, y1, z0, z1):
    v = [(x, y, z) for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)]
    # vertex index = 4*ix + 2*iy + iz
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    tris = []
    for a, b, c, d in quads:
        tris += [(a, b, c), (a, c, d)]
    return v, tris


def cylinder(radius, z0, z1, segments=24):
    """Cylinder along local Z."""
    v, tris = [], []
    for z in (z0, z1):
        for i in range(segments):
            a = 2 * math.pi * i / segments
            v.append((radius * math.cos(a), radius * math.sin(a), z))
    for i in range(segments):
        j = (i + 1) % segments
        tris += [(i, j, segments + j), (i, segments + j, segments + i)]
    for z, base in ((z0, 0), (z1, segments)):
        c = len(v)
        v.append((0.0, 0.0, z))
        for i in range(segments):
            j = (i + 1) % segments
            tris.append((c, base + j, base + i) if z == z0 else (c, base + i, base + j))
    return v, tris


def write_glb(path, mesh, color=(0.7, 0.7, 0.7, 1.0), name="mesh"):
    verts, tris = mesh
    pos = [to_gltf_xyz(p) for p in verts]
    pb = b"".join(struct.pack("<3f", *p) for p in pos)
    ib = b"".join(struct.pack("<3H", *t) for t in tris)
    ib += b"\0" * (-len(ib) % 4)
    blob = pb + ib
    lo = [min(p[i] for p in pos) for i in range(3)]
    hi = [max(p[i] for p in pos) for i in range(3)]
    doc = {
        "asset": {"version": "2.0", "generator": "callform example"},
        "scene": 0, "scenes": [{"nodes": [0]}], "nodes": [{"mesh": 0, "name": name}],
        "meshes": [{"name": name, "primitives": [
            {"attributes": {"POSITION": 0}, "indices": 1, "material": 0}]}],
        "materials": [{"pbrMetallicRoughness": {"baseColorFactor": list(color),
                                                "metallicFactor": 0.0}}],
        "accessors": [
            {"bufferView": 0, "componentType": 5126, "count": len(pos), "type": "VEC3",
             "min": lo, "max": hi},
            {"bufferView": 1, "componentType": 5123, "count": len(tris) * 3, "type": "SCALAR"}],
        "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": len(pb), "target": 34962},
                        {"buffer": 0, "byteOffset": len(pb), "byteLength": len(tris) * 6,
                         "target": 34963}],
        "buffers": [{"byteLength": len(blob)}],
    }
    js = json.dumps(doc, separators=(",", ":"), sort_keys=True).encode()
    js += b" " * (-len(js) % 4)
    total = 12 + 8 + len(js) + 8 + len(blob)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, total))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js)
        f.write(struct.pack("<II", len(blob), 0x004E4942) + blob)
