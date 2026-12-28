"""Validation of assembly.json and component.json (hand-written; mirrors schemas/*.json)."""
import json
import math
import os
import re

from . import fk

ASSEMBLY_SCHEMA = "callform.assembly/1"
COMPONENT_SCHEMA = "callform.component/1"
COMPOSITE_SCHEMA = "callform.component/2"
ID_RE = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9_.\-]*$")


class Issues(list):
    def add(self, code, message, path=""):
        self.append({"code": code, "message": message, "path": path})


def _num(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _vec(v, n):
    return isinstance(v, list) and len(v) == n and all(_num(c) for c in v)


def _keys(obj, allowed, path, iss):
    for k in obj:
        if k not in allowed:
            iss.add("unknown_key", "unknown key %r" % k, path + "/" + k)


def _relpath_ok(v):
    return (isinstance(v, str) and v and not v.startswith("/") and "\\" not in v
            and not re.match(r"^[A-Za-z]:", v) and ".." not in v.split("/"))


def _frame(obj, path, iss, what, extra=()):
    if not isinstance(obj, dict):
        iss.add("type", "%s must be an object" % what, path)
        return
    _keys(obj, {"position", "quaternion"} | set(extra), path, iss)
    if "position" in obj and not _vec(obj["position"], 3):
        iss.add("frame_invalid", "position must be 3 finite numbers", path + "/position")
    if "quaternion" in obj:
        q = obj["quaternion"]
        if not _vec(q, 4) or all(c == 0 for c in q):
            iss.add("frame_invalid", "quaternion must be 4 finite numbers (x,y,z,w), not all zero",
                    path + "/quaternion")


def _check_extras(value):
    if not isinstance(value, dict):
        raise ValueError("extras must be a JSON object")
    try:
        json.dumps(value, allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise ValueError("extras must contain valid JSON values") from exc


def _project_path(value):
    return (isinstance(value, str) and bool(value) and not value.startswith("/")
            and not re.match(r"^[A-Za-z]:", value) and '\\' not in value)


def validate_component(doc, path=""):
    """Validate a parsed component.json; returns Issues."""
    iss = Issues()
    if not isinstance(doc, dict):
        iss.add("type", "component descriptor must be an object", path)
        return iss
    composite = doc.get("schema") == COMPOSITE_SCHEMA
    keys = {"schema", "id", "variant", "model", "ports", "units", "extras"}
    if composite:
        keys.update(("components", "instances", "joints", "constraints"))
        for key, typ in (("components", dict), ("instances", dict), ("joints", list), ("constraints", list)):
            if key in doc and not isinstance(doc[key], typ):
                iss.add("type", "invalid " + key, path + "/" + key)
        refs = doc.get("components", {})
        if isinstance(refs, dict):
            for name, ref in refs.items():
                if not (ID_RE.fullmatch(name) and isinstance(ref, dict) and set(ref) == {"descriptor"}
                        and _project_path(ref["descriptor"])):
                    iss.add("reference_invalid", "invalid reference " + name, path + "/components/" + name)
    _keys(doc, keys, path, iss)
    if "extras" in doc:
        try:
            _check_extras(doc["extras"])
        except ValueError as exc:
            iss.add("type", str(exc), path + "/extras")
    if not composite and doc.get("schema") != COMPONENT_SCHEMA:
        iss.add("schema_mismatch", "schema must be %r" % COMPONENT_SCHEMA, path + "/schema")
    if not (isinstance(doc.get("id"), str) and ID_RE.match(doc["id"])):
        iss.add("id_invalid", "id must match %s" % ID_RE.pattern, path + "/id")
    if "variant" in doc and not (isinstance(doc["variant"], str) and ID_RE.match(doc["variant"])):
        iss.add("id_invalid", "variant must match %s" % ID_RE.pattern, path + "/variant")
    if composite:
        if "model" in doc and not _project_path(doc["model"]):
            iss.add("path_invalid", "expected relative POSIX path", path + "/model")
    elif not _relpath_ok(doc.get("model")):
        iss.add("path_invalid", "model must be a relative POSIX path without '..'", path + "/model")
    if "units" in doc and doc["units"] != {"length": "m", "angle": "deg"}:
        iss.add("units_invalid", 'units, if present, must be {"length":"m","angle":"deg"}',
                path + "/units")
    ports = doc.get("ports")
    if not isinstance(ports, dict):
        iss.add("type", "ports must be an object", path + "/ports")
    else:
        for name, fr in ports.items():
            if not ID_RE.match(name):
                iss.add("id_invalid", "port name %r invalid" % name, path + "/ports/" + name)
            if composite and isinstance(fr, dict) and "source" in fr:
                ep = fr["source"]
                if set(fr) != {"source"} or not isinstance(ep, dict) or set(ep) != {"instance", "port"}:
                    iss.add("source_invalid", "expected instance and port", path + "/ports/" + name)
                continue
            _frame(fr, path + "/ports/" + name, iss, "port", extra=("kind",))
            if isinstance(fr, dict) and "kind" in fr and not (
                    isinstance(fr["kind"], str) and fr["kind"]):
                iss.add("kind_invalid", "kind must be a non-empty string",
                        path + "/ports/%s/kind" % name)
    return iss


def _endpoint(ep, path, iss, doc, ports):
    if not isinstance(ep, dict):
        iss.add("type", "endpoint must be an object", path)
        return
    _keys(ep, {"instance", "port"}, path, iss)
    inst = ep.get("instance")
    if not isinstance(inst, str) or inst not in (doc.get("instances") or {}):
        iss.add("unknown_instance", "unknown instance %r" % (inst,), path + "/instance")
        return
    if "port" in ep:
        comp = doc["instances"][inst].get("component") if isinstance(doc["instances"][inst], dict) else None
        if comp in ports and ep["port"] not in ports[comp]:
            iss.add("unknown_port", "component %r has no port %r" % (comp, ep["port"]),
                    path + "/port")
        elif not isinstance(ep["port"], str):
            iss.add("type", "port must be a string", path + "/port")


def _port_kind(ep, doc, ports):
    """(component key, port name, declared kind or None) of an endpoint with a known port."""
    if not (isinstance(ep, dict) and isinstance(ep.get("port"), str)
            and isinstance(ep.get("instance"), str)):
        return None
    inst = (doc.get("instances") or {}).get(ep["instance"])
    comp = inst.get("component") if isinstance(inst, dict) else None
    fr = (ports.get(comp) or {}).get(ep["port"])
    if not isinstance(fr, dict) or not isinstance(fr.get("kind"), str):
        return None
    return comp, ep["port"], fr["kind"]


def _kinds(e, path, iss, doc, ports):
    """If both connected ports declare a kind, the kinds must be exactly equal."""
    p, c = _port_kind(e.get("parent"), doc, ports), _port_kind(e.get("child"), doc, ports)
    if p and c and p[2] != c[2]:
        iss.add("port_kind_mismatch",
                "parent port %s.%s has kind %r but child port %s.%s has kind %r"
                % (p[0], p[1], p[2], c[0], c[1], c[2]), path)


def _edge(e, path, iss, doc, ports, is_joint):
    """Validate a joint (is_joint) or constraint object. Returns the type or None."""
    if not isinstance(e, dict):
        iss.add("type", "must be an object", path)
        return None
    allowed = {"id", "type", "parent", "child", "limits", "pitch", "handedness"}
    if is_joint:
        allowed.add("initial")
    _keys(e, allowed, path, iss)
    if not (isinstance(e.get("id"), str) and ID_RE.match(e["id"])):
        iss.add("id_invalid", "id must match %s" % ID_RE.pattern, path + "/id")
    t = e.get("type")
    if t not in fk.JOINT_DOFS:
        iss.add("unknown_joint_type", "type must be one of %s" % ", ".join(fk.JOINT_DOFS),
                path + "/type")
        t = None
    for side in ("parent", "child"):
        if side not in e:
            iss.add("missing_key", "%s is required" % side, path + "/" + side)
        else:
            _endpoint(e[side], path + "/" + side, iss, doc, ports)
    _kinds(e, path, iss, doc, ports)
    if isinstance(e.get("parent"), dict) and e.get("parent") == e.get("child"):
        iss.add("self_edge", "parent and child must differ", path)
    elif (isinstance(e.get("parent"), dict) and isinstance(e.get("child"), dict)
          and e["parent"].get("instance") == e["child"].get("instance")):
        iss.add("self_edge", "parent and child instances must differ", path)
    if t is None:
        return None
    dofs = dict(fk.JOINT_DOFS[t])
    for key in ("initial", "limits"):
        if key not in e:
            continue
        obj = e[key]
        if not isinstance(obj, dict):
            iss.add("type", "%s must be an object" % key, path + "/" + key)
            continue
        for d, val in obj.items():
            p = "%s/%s/%s" % (path, key, d)
            if d not in dofs:
                iss.add("unknown_dof", "joint type %s has no DOF %r (DOFs: %s)"
                        % (t, d, ", ".join(dofs) or "none"), p)
            elif key == "initial":
                if not _num(val):
                    iss.add("value_invalid", "initial value must be a finite number", p)
            elif val is not None:
                if not isinstance(val, dict):
                    iss.add("limit_invalid", "limit must be null or {min,max}", p)
                    continue
                _keys(val, {"min", "max"}, p, iss)
                for b in ("min", "max"):
                    if val.get(b) is not None and not _num(val[b]):
                        iss.add("limit_invalid", "%s must be a finite number or null" % b,
                                p + "/" + b)
                lo, hi = val.get("min"), val.get("max")
                if _num(lo) and _num(hi) and lo > hi:
                    iss.add("limit_invalid", "min > max", p)
    if is_joint and isinstance(e.get("initial"), dict):
        try:
            fk.joint_values({"type": t, "id": e.get("id"), "limits": e.get("limits")
                             if isinstance(e.get("limits"), dict) else None,
                             "initial": {k: v for k, v in e["initial"].items() if _num(v)}})
        except fk.FKError as err:
            if "outside limits" in str(err):
                iss.add("initial_out_of_range", str(err), path + "/initial")
            # unknown DOFs already reported
        except (TypeError, AttributeError):
            pass
    if t == "helical":
        if not (_num(e.get("pitch")) and e["pitch"] > 0):
            iss.add("pitch_invalid", "helical joints require pitch > 0 (metres per revolution)",
                    path + "/pitch")
        if e.get("handedness", "right") not in fk.HANDEDNESS:
            iss.add("handedness_invalid", "handedness must be 'right' or 'left'",
                    path + "/handedness")
    else:
        for k in ("pitch", "handedness"):
            if k in e:
                iss.add("unknown_key", "%s is only valid for helical joints" % k, path + "/" + k)
    return t


def _tree(doc, iss):
    """Joints must form a tree rooted at ``root`` covering all instances."""
    root = doc.get("root")
    parent_of = {}
    for i, j in enumerate(doc.get("joints") or []):
        if not (isinstance(j, dict) and isinstance(j.get("parent"), dict)
                and isinstance(j.get("child"), dict)):
            continue
        p, c = j["parent"].get("instance"), j["child"].get("instance")
        if c not in doc["instances"] or p not in doc["instances"]:
            continue
        if c == root:
            iss.add("root_has_parent", "root instance %r cannot be a joint child" % root,
                    "/joints/%d/child" % i)
        elif c in parent_of:
            iss.add("multiple_parents", "instance %r already has a parent joint %r; use "
                    "'constraints' for extra (closed-loop) edges" % (c, parent_of[c][1]),
                    "/joints/%d/child" % i)
        else:
            parent_of[c] = (p, j.get("id"))
    if root not in doc["instances"]:
        return
    for inst in doc["instances"]:
        seen, cur = set(), inst
        while cur != root and cur in parent_of and cur not in seen:
            seen.add(cur)
            cur = parent_of[cur][0]
        if cur != root:
            iss.add("not_in_tree", ("instance %r is in a joint cycle" if cur in seen else
                                    "instance %r is not connected to root by joints") % inst,
                    "/instances/" + inst)


def load_json(path):
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


def load_ports(assembly_dir, doc, iss=None):
    """Read component descriptors; returns (ports {key: {name: frame}}, descriptors)."""
    ports, descs = {}, {}
    for key, ref in (doc.get("components") or {}).items():
        if not (isinstance(ref, dict) and _relpath_ok(ref.get("descriptor"))):
            continue
        p = os.path.join(assembly_dir, *ref["descriptor"].split("/"))
        try:
            d = load_json(p)
        except (OSError, ValueError):
            continue
        if isinstance(d, dict) and isinstance(d.get("ports"), dict):
            ports[key] = {k: v for k, v in d["ports"].items() if isinstance(v, dict)}
            descs[key] = d
    return ports, descs


def validate_assembly(doc, base_dir, check_files=True):
    """Validate a parsed assembly document. ``base_dir``: directory of assembly.json."""
    iss = Issues()
    if not isinstance(doc, dict):
        iss.add("type", "assembly must be a JSON object", "")
        return iss
    _keys(doc, {"schema", "name", "description", "components", "instances", "root",
                "root_transform", "joints", "constraints"}, "", iss)
    if doc.get("schema") != ASSEMBLY_SCHEMA:
        iss.add("schema_mismatch", "schema must be %r" % ASSEMBLY_SCHEMA, "/schema")
    comps = doc.get("components")
    ports, descs = {}, {}
    if not isinstance(comps, dict) or not comps:
        iss.add("type", "components must be a non-empty object", "/components")
        comps = {}
    for key, ref in comps.items():
        p = "/components/" + key
        if not ID_RE.match(key):
            iss.add("id_invalid", "component key %r invalid" % key, p)
        if not isinstance(ref, dict):
            iss.add("type", "component reference must be an object", p)
            continue
        _keys(ref, {"model", "descriptor", "build"}, p, iss)
        for k in ("model", "descriptor"):
            if not _relpath_ok(ref.get(k)):
                iss.add("path_invalid", "%s must be a relative POSIX path without '..'" % k,
                        "%s/%s" % (p, k))
            elif check_files and not os.path.isfile(os.path.join(base_dir, *ref[k].split("/"))):
                iss.add("artifact_missing", "%s file not found: %s" % (k, ref[k]),
                        "%s/%s" % (p, k))
        b = ref.get("build")
        if b is not None:
            if not isinstance(b, dict):
                iss.add("type", "build must be an object", p + "/build")
            else:
                _keys(b, {"manifest", "variant", "output"}, p + "/build", iss)
                for k in ("manifest", "output"):
                    if not _relpath_ok(b.get(k)):
                        iss.add("path_invalid", "build.%s must be a relative POSIX path" % k,
                                "%s/build/%s" % (p, k))
                if "variant" in b and not (isinstance(b["variant"], str) and b["variant"]):
                    iss.add("type", "build.variant must be a string", p + "/build/variant")
    if check_files:
        ports, descs = load_ports(base_dir, doc)
        for key, ref in comps.items():
            if not (isinstance(ref, dict) and _relpath_ok(ref.get("descriptor"))):
                continue
            dp = os.path.join(base_dir, *ref["descriptor"].split("/"))
            if not os.path.isfile(dp):
                continue
            try:
                d = load_json(dp)
            except ValueError as e:
                iss.add("descriptor_invalid", "descriptor is not valid JSON: %s" % e,
                        "/components/%s/descriptor" % key)
                continue
            if isinstance(d, dict) and d.get("schema") == COMPOSITE_SCHEMA:
                iss.add("schema_mismatch", "assembly/1 requires component/1", "/components/" + key)
                continue
            for i in validate_component(d):
                i["path"] = "/components/%s/descriptor%s" % (key, i["path"])
                iss.append(i)
            if isinstance(d, dict) and _relpath_ok(d.get("model")) and _relpath_ok(ref.get("model")):
                want = os.path.normpath(os.path.join(os.path.dirname(dp), *d["model"].split("/")))
                got = os.path.normpath(os.path.join(base_dir, *ref["model"].split("/")))
                if want != got:
                    iss.add("model_mismatch", "descriptor model %r differs from components.%s.model"
                            % (d["model"], key), "/components/%s/model" % key)
    insts = doc.get("instances")
    if not isinstance(insts, dict) or not insts:
        iss.add("type", "instances must be a non-empty object", "/instances")
        insts = {}
        doc = dict(doc, instances={})
    for iid, inst in insts.items():
        p = "/instances/" + iid
        if not ID_RE.match(iid):
            iss.add("id_invalid", "instance id %r invalid" % iid, p)
        if not isinstance(inst, dict):
            iss.add("type", "instance must be an object", p)
            continue
        _keys(inst, {"component"}, p, iss)
        if inst.get("component") not in comps:
            iss.add("unknown_component", "unknown component %r" % (inst.get("component"),),
                    p + "/component")
    if "root" not in doc or doc["root"] not in insts:
        iss.add("unknown_instance", "root must name an instance", "/root")
    if "root_transform" in doc:
        _frame(doc["root_transform"], "/root_transform", iss, "root_transform")
    seen = {}
    for sect, is_joint in (("joints", True), ("constraints", False)):
        lst = doc.get(sect, [])
        if not isinstance(lst, list):
            iss.add("type", "%s must be an array" % sect, "/" + sect)
            continue
        for i, e in enumerate(lst):
            path = "/%s/%d" % (sect, i)
            _edge(e, path, iss, doc, ports, is_joint)
            if isinstance(e, dict) and isinstance(e.get("id"), str):
                if e["id"] in seen:
                    iss.add("duplicate_id", "id %r also used at %s" % (e["id"], seen[e["id"]]),
                            path + "/id")
                seen[e["id"]] = path
    if isinstance(doc.get("joints", []), list):
        _tree(doc, iss)
    return iss
