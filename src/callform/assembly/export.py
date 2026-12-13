"""Static GLB export of an assembly (stdlib only, no Blender).

Combines the component GLBs of an ``assembly.json`` into one glTF 2.0 binary:

* one glTF mesh set per *component* (all instances of a component share the same meshes),
* one node per *instance*, named by the instance id and nested like the joint tree
  (child local transform = ``P * M(q) * inverse(C)``, converted to glTF axes),
* materials, samplers, textures and embedded images deduplicated by content.

Joints are posed at their ``initial`` values (or ``values``). No animation, physics or
collision data is written.
"""
import hashlib
import json
import os
import struct

from . import fk
from .validate import load_json, validate_assembly

ASSEMBLY_NAME = "assembly.json"
_JSON, _BIN = 0x4E4F534A, 0x004E4942


class ExportError(Exception):
    def __init__(self, code, message):
        Exception.__init__(self, message)
        self.code, self.message = code, message

    def to_dict(self):
        return {"code": self.code, "message": self.message}


def read_glb(path):
    """Returns ``(gltf dict, bin bytes)`` of a GLB file."""
    with open(path, "rb") as f:
        data = f.read()
    if len(data) < 20:
        raise ExportError("glb_invalid", "%s: not a valid GLB" % path)
    magic, version, length = struct.unpack_from("<4sII", data, 0)
    if magic != b"glTF" or version != 2 or length != len(data):
        raise ExportError("glb_invalid", "%s: not a valid GLB 2.0 file" % path)
    gltf, binary, off = None, b"", 12
    while off + 8 <= len(data):
        clen, ctype = struct.unpack_from("<II", data, off)
        chunk = data[off + 8: off + 8 + clen]
        if ctype == _JSON and gltf is None:
            try:
                gltf = json.loads(chunk.decode("utf-8"))
            except ValueError as e:
                raise ExportError("glb_invalid", "%s: bad JSON chunk: %s" % (path, e))
        elif ctype == _BIN and not binary:
            binary = chunk
        off += 8 + clen + (-clen % 4)
    if gltf is None:
        raise ExportError("glb_invalid", "%s: no JSON chunk" % path)
    return gltf, binary


def write_glb(path, gltf, binary):
    js = json.dumps(gltf, separators=(",", ":")).encode("utf-8")
    js += b" " * (-len(js) % 4)
    binary = bytes(binary) + b"\0" * (-len(binary) % 4)
    chunks = struct.pack("<II", len(js), _JSON) + js
    if binary:
        chunks += struct.pack("<II", len(binary), _BIN) + binary
    with open(path, "wb") as f:
        f.write(struct.pack("<4sII", b"glTF", 2, 12 + len(chunks)))
        f.write(chunks)


def _canon(obj):
    return json.dumps(obj, sort_keys=True, separators=(",", ":"))


def _remap_textures(obj, tex_map):
    """Rewrite every textureInfo ``index`` (materials and their extensions) via tex_map."""
    if isinstance(obj, dict):
        for k, v in obj.items():
            if isinstance(v, dict) and "index" in v and k.lower().endswith("texture"):
                v["index"] = tex_map[v["index"]]
            else:
                _remap_textures(v, tex_map)
    elif isinstance(obj, list):
        for v in obj:
            _remap_textures(v, tex_map)


class _Combined:
    def __init__(self):
        self.g = {"asset": {"version": "2.0", "generator": "callform assembly export"},
                  "scene": 0, "scenes": [{"nodes": []}], "nodes": [], "meshes": [],
                  "accessors": [], "bufferViews": [], "buffers": [{"byteLength": 0}]}
        self.bin = bytearray()
        self.image_bv = {}
        self.dedup = {}
        self.templates = {}

    def _add_bv(self, data, extra):
        self.bin += b"\0" * (-len(self.bin) % 4)
        bv = {"buffer": 0, "byteOffset": len(self.bin), "byteLength": len(data)}
        bv.update(extra)
        self.bin += data
        self.g["bufferViews"].append(bv)
        return len(self.g["bufferViews"]) - 1

    def _dedup(self, kind, obj):
        key = (kind, _canon(obj))
        lst = self.g.setdefault(kind, [])
        if key not in self.dedup:
            lst.append(obj)
            self.dedup[key] = len(lst) - 1
        return self.dedup[key]

    def add_component(self, key, path):
        src, blob = read_glb(path)
        for b in src.get("buffers", [])[:1]:
            if "uri" in b:
                raise ExportError("glb_external_data", "%s: external buffer URIs are not supported" % path)
        if len(src.get("buffers", [])) > 1:
            raise ExportError("glb_invalid", "%s: more than one buffer" % path)
        for im in src.get("images", []):
            if "bufferView" not in im and not str(im.get("uri", "")).startswith("data:"):
                raise ExportError("glb_external_data",
                                  "%s: external image URIs are not supported (embed textures)" % path)
        image_bvs = {im["bufferView"] for im in src.get("images", []) if "bufferView" in im}
        bv_map = {}
        for i, bv in enumerate(src.get("bufferViews", [])):
            off = bv.get("byteOffset", 0)
            data = blob[off: off + bv["byteLength"]]
            extra = {k: v for k, v in bv.items() if k not in ("buffer", "byteOffset", "byteLength")}
            if i in image_bvs:
                h = hashlib.sha1(data).hexdigest()
                if h not in self.image_bv:
                    self.image_bv[h] = self._add_bv(data, extra)
                bv_map[i] = self.image_bv[h]
            else:
                bv_map[i] = self._add_bv(data, extra)
        acc_map = {}
        for i, acc in enumerate(src.get("accessors", [])):
            a = dict(acc)
            if "bufferView" in a:
                a["bufferView"] = bv_map[a["bufferView"]]
            if "sparse" in a:
                raise ExportError("glb_unsupported", "%s: sparse accessors are not supported" % path)
            self.g["accessors"].append(a)
            acc_map[i] = len(self.g["accessors"]) - 1

        def image(im):
            im = dict(im)
            if "bufferView" in im:
                im["bufferView"] = bv_map[im["bufferView"]]
            return im
        img_map = {i: self._dedup("images", image(im)) for i, im in enumerate(src.get("images", []))}
        smp_map = {i: self._dedup("samplers", dict(s)) for i, s in enumerate(src.get("samplers", []))}
        tex_map = {}
        for i, t in enumerate(src.get("textures", [])):
            t = dict(t)
            if "source" in t:
                t["source"] = img_map[t["source"]]
            if "sampler" in t:
                t["sampler"] = smp_map[t["sampler"]]
            tex_map[i] = self._dedup("textures", t)
        mat_map = {}
        for i, m in enumerate(src.get("materials", [])):
            m = json.loads(json.dumps(m))
            _remap_textures(m, tex_map)
            mat_map[i] = self._dedup("materials", m)
        mesh_map = {}
        for i, mesh in enumerate(src.get("meshes", [])):
            mesh = json.loads(json.dumps(mesh))
            for p in mesh["primitives"]:
                p["attributes"] = {k: acc_map[v] for k, v in p["attributes"].items()}
                if "indices" in p:
                    p["indices"] = acc_map[p["indices"]]
                if "material" in p:
                    p["material"] = mat_map[p["material"]]
                if "targets" in p:
                    p["targets"] = [{k: acc_map[v] for k, v in t.items()} for t in p["targets"]]
            self.g["meshes"].append(mesh)
            mesh_map[i] = len(self.g["meshes"]) - 1
        for k in ("extensionsUsed", "extensionsRequired"):
            if src.get(k):
                self.g[k] = sorted(set(self.g.get(k, [])) | set(src[k]))
        scenes = src.get("scenes") or [{"nodes": []}]
        self.templates[key] = {"src_nodes": src.get("nodes", []), "mesh_map": mesh_map,
                               "roots": scenes[src.get("scene", 0)].get("nodes", [])}

    def _clone(self, key, idx):
        t = self.templates[key]
        n = dict(t["src_nodes"][idx])
        if "mesh" in n:
            n["mesh"] = t["mesh_map"][n["mesh"]]
        for k in ("skin", "camera"):
            n.pop(k, None)
        kids = [self._clone(key, c) for c in n.pop("children", [])]
        if kids:
            n["children"] = kids
        self.g["nodes"].append(n)
        return len(self.g["nodes"]) - 1

    def add_instance(self, name, key, trs, extras):
        children = [self._clone(key, r) for r in self.templates[key]["roots"]]
        node = {"name": name, "extras": extras}
        if children:
            node["children"] = children
        node.update(trs)
        self.g["nodes"].append(node)
        return len(self.g["nodes"]) - 1

    def finish(self):
        self.g["buffers"][0]["byteLength"] = len(self.bin) + (-len(self.bin) % 4)
        for k in ("images", "samplers", "textures", "materials"):
            if k in self.g and not self.g[k]:
                del self.g[k]
        if not self.bin:
            del self.g["buffers"]
            if not self.g["bufferViews"]:
                del self.g["bufferViews"]
        return self.g, self.bin


def _trs(m):
    """Callform-coordinate 4x4 -> glTF TRS (Y-up) dict."""
    p = fk.pose(fk.to_gltf(m))
    return {"translation": [round(c, 9) for c in p["position"]],
            "rotation": [round(c, 9) for c in p["quaternion"]]}


def build_gltf(assembly_path, values=None):
    """Returns ``(gltf, binary, world)``; ``world`` = ``{instance: 4x4}`` in Callform axes."""
    path = os.path.abspath(assembly_path)
    base = os.path.dirname(path)
    asm = load_json(path)
    issues = validate_assembly(asm, base)
    if issues:
        raise ExportError("assembly_invalid", "assembly is invalid (%d issue(s)); first: %s %s" % (
            len(issues), issues[0]["path"] or "/", issues[0]["message"]))
    ports, comb = {}, _Combined()
    for key, ref in asm["components"].items():
        ports[key] = load_json(os.path.join(base, *ref["descriptor"].split("/")))["ports"]
        comb.add_component(key, os.path.join(base, *ref["model"].split("/")))
    try:
        world = fk.solve(asm, ports, values)
    except fk.FKError as e:
        raise ExportError("fk_error", str(e))
    by_parent, order = {}, [asm["root"]]
    for j in asm.get("joints", []):
        by_parent.setdefault(j["parent"]["instance"], []).append(j["child"]["instance"])
    for iid in order:
        order.extend(by_parent.get(iid, []))
    local = {asm["root"]: world[asm["root"]]}
    for j in asm.get("joints", []):
        p, c = j["parent"]["instance"], j["child"]["instance"]
        local[c] = fk.mul(fk.invert_rigid(world[p]), world[c])
    node_of = {}
    for iid in reversed(order):  # children first
        comp = asm["instances"][iid]["component"]
        node_of[iid] = comb.add_instance(iid, comp, _trs(local[iid]),
                                         {"instance": iid, "component": comp})
    for iid in order:
        kids = [node_of[c] for c in by_parent.get(iid, [])]
        if kids:
            node = comb.g["nodes"][node_of[iid]]
            node["children"] = node.get("children", []) + kids
    comb.g["nodes"].append({"name": asm.get("name", "assembly"), "children": [node_of[asm["root"]]],
                            "extras": {"schema": asm["schema"],
                                       "up": "glTF Y-up; Callform Z-up -> (x, z, -y)"}})
    comb.g["scenes"][0]["nodes"] = [len(comb.g["nodes"]) - 1]
    gltf, binary = comb.finish()
    return gltf, binary, world


def export_assembly(assembly_path, output, values=None):
    """Write the combined static GLB; returns a summary dict."""
    gltf, binary, world = build_gltf(assembly_path, values)
    out = os.path.abspath(output)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    write_glb(out, gltf, binary)
    return {"output": out, "instances": len(world), "meshes": len(gltf["meshes"]),
            "materials": len(gltf.get("materials", [])), "images": len(gltf.get("images", [])),
            "bytes": os.path.getsize(out)}
