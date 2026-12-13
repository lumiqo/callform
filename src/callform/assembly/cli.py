"""``callform assembly list|build|validate``."""
import json
import os
import sys

from ..manifest import ManifestError, load_manifest, resolve_manifest
from . import validate as V

EXIT_OK, EXIT_FAILED, EXIT_USAGE = 0, 1, 2
SCHEMA = 1
ASSEMBLY_NAME = "assembly.json"


def _out(obj):
    sys.stdout.write(json.dumps(obj, indent=2) + "\n")
    sys.stdout.flush()


def _usage(args, code, message, path=None):
    err = {"code": code, "message": message}
    if path:
        err["path"] = path
    if args.json:
        _out({"schema": SCHEMA, "ok": False, "error": err})
    else:
        sys.stderr.write("error: %s\n" % message)
    return EXIT_USAGE


def _resolve(target):
    t = os.path.abspath(target or ".")
    return os.path.join(t, ASSEMBLY_NAME) if os.path.isdir(t) else t


def _load(args):
    """Returns (path, doc) or an exit code."""
    path = _resolve(args.assembly)
    try:
        doc = V.load_json(path)
    except OSError as e:
        return _usage(args, "assembly_not_found", "cannot read %s: %s" % (path, e), path)
    except ValueError as e:
        return _usage(args, "assembly_invalid_json", "%s is not valid JSON: %s" % (path, e), path)
    if not isinstance(doc, dict):
        return _usage(args, "assembly_invalid", "%s: top level must be an object" % path, path)
    return path, doc


def _abs(base, rel):
    return os.path.normpath(os.path.join(base, *str(rel).split("/")))


def _comp_info(base, key, ref):
    ref = ref if isinstance(ref, dict) else {}
    info = {"id": key}
    for k in ("model", "descriptor"):
        p = _abs(base, ref[k]) if isinstance(ref.get(k), str) else None
        info[k] = {"path": p, "exists": bool(p and os.path.isfile(p))}
    b = ref.get("build")
    info["build"] = None
    if isinstance(b, dict) and isinstance(b.get("manifest"), str) and isinstance(b.get("output"), str):
        info["build"] = {"manifest": _abs(base, b["manifest"]), "output": _abs(base, b["output"]),
                         "variant": b.get("variant", "preview")}
    return info


def cmd_list(args):
    r = _load(args)
    if isinstance(r, int):
        return r
    path, doc = r
    base = os.path.dirname(path)
    comps = [_comp_info(base, k, v) for k, v in (doc.get("components") or {}).items()]
    counts = {}
    for inst in (doc.get("instances") or {}).values():
        c = inst.get("component") if isinstance(inst, dict) else None
        counts[c] = counts.get(c, 0) + 1
    for c in comps:
        c["instances"] = counts.get(c["id"], 0)
    n = {k: len(doc.get(k) or []) for k in ("joints", "constraints")}
    if args.json:
        _out({"schema": SCHEMA, "ok": True, "assembly": path, "name": doc.get("name"),
              "root": doc.get("root"), "components": comps,
              "instances": len(doc.get("instances") or {}), **n})
    else:
        print("%s (%s)\n  root %s, %d instance(s), %d joint(s), %d constraint(s)"
              % (doc.get("name") or "assembly", path, doc.get("root"),
                 len(doc.get("instances") or {}), n["joints"], n["constraints"]))
        for c in comps:
            print("  %-16s x%d model %s descriptor %s%s" % (
                c["id"], c["instances"], "ok" if c["model"]["exists"] else "missing",
                "ok" if c["descriptor"]["exists"] else "missing",
                " build:%s" % c["build"]["variant"] if c["build"] else ""))
    return EXIT_OK


def cmd_validate(args):
    r = _load(args)
    if isinstance(r, int):
        return r
    path, doc = r
    issues = V.validate_assembly(doc, os.path.dirname(path))
    ok = not issues
    if args.json:
        _out({"schema": SCHEMA, "ok": ok, "assembly": path, "issues": list(issues)})
    else:
        for i in issues:
            print("%s: %s %s" % (i["code"], i["path"] or "/", i["message"]))
        print("%s: %d issue(s)" % ("valid" if ok else "INVALID", len(issues)))
    return EXIT_OK if ok else EXIT_FAILED


def cmd_build(args):
    from ..cli import execute_build
    r = _load(args)
    if isinstance(r, int):
        return r
    path, doc = r
    base = os.path.dirname(path)
    comps = doc.get("components") if isinstance(doc.get("components"), dict) else {}
    selected = args.component or list(comps)
    for c in selected:
        if c not in comps:
            return _usage(args, "unknown_component", "unknown component %r (available: %s)"
                          % (c, ", ".join(comps)), path)
    results, ok = [], True
    for key in selected:
        info = _comp_info(base, key, comps[key])
        b = info["build"]
        if b is None:
            if args.component:
                return _usage(args, "no_build", "component %r has no build entry" % key, path)
            results.append({"component": key, "skipped": True, "ok": True,
                            "reason": "no build entry"})
            continue
        try:
            project = load_manifest(resolve_manifest(b["manifest"]))
        except ManifestError as e:
            results.append({"component": key, "ok": False, "error": e.to_dict()})
            ok = False
            continue
        if b["variant"] not in project.modes:
            results.append({"component": key, "ok": False, "error": {
                "code": "unknown_mode", "message": "variant %r not defined (available: %s)" % (
                    b["variant"], ", ".join(sorted(project.modes)))}})
            ok = False
            continue
        res = execute_build(project, b["variant"], b["output"], None, args.json)
        # the assembly's declared artifacts must exist after the build
        for k in ("model", "descriptor"):
            if res["ok"] and not os.path.isfile(info[k]["path"] or ""):
                res["ok"] = False
                res["error"] = {"code": "missing_artifacts",
                                "message": "assembly %s not produced: %s" % (k, info[k]["path"])}
        res = dict(res, component=key, variant=b["variant"])
        ok = ok and res["ok"]
        results.append(res)
        if not args.json:
            print("%s %s [%s]" % ("built" if res["ok"] else "FAILED", key, b["variant"]))
            if res["error"]:
                sys.stderr.write("error: %s\n" % res["error"]["message"])
    if args.json:
        _out({"schema": SCHEMA, "ok": ok, "assembly": path, "builds": results})
    return EXIT_OK if ok else EXIT_FAILED


def cmd_export(args):
    from . import export as X
    r = _load(args)
    if isinstance(r, int):
        return r
    path, _ = r
    try:
        info = X.export_assembly(path, args.output)
    except X.ExportError as e:
        if args.json:
            _out({"schema": SCHEMA, "ok": False, "assembly": path, "error": e.to_dict()})
        else:
            sys.stderr.write("error: %s\n" % e.message)
        return EXIT_FAILED
    except OSError as e:
        return _usage(args, "io_error", str(e), path)
    if args.json:
        _out(dict(info, schema=SCHEMA, ok=True, assembly=path))
    else:
        print("wrote %s: %d instances, %d meshes, %d materials, %d images, %d bytes" % (
            info["output"], info["instances"], info["meshes"], info["materials"],
            info["images"], info["bytes"]))
    return EXIT_OK


def add_parser(sub):
    a = sub.add_parser("assembly", help="rigid assembly tools (list/build/validate/export)")
    asub = a.add_subparsers(dest="assembly_cmd")
    a.set_defaults(fn=lambda args: (a.print_help(sys.stderr), EXIT_USAGE)[1])
    p = asub.add_parser("export", help="export a static combined GLB (default joint pose)")
    p.add_argument("assembly", nargs="?", default=".",
                   help="assembly.json or a directory containing it")
    p.add_argument("--output", "-o", required=True, metavar="FILE", help="GLB file to write")
    p.add_argument("--json", action="store_true")
    p.set_defaults(fn=cmd_export)
    for name, fn, h in (("list", cmd_list, "list components and instances"),
                        ("validate", cmd_validate, "validate assembly.json and artifacts"),
                        ("build", cmd_build, "build component artifacts (all or --component)")):
        p = asub.add_parser(name, help=h)
        p.add_argument("assembly", nargs="?", default=".",
                       help="assembly.json or a directory containing it")
        p.add_argument("--json", action="store_true")
        if name == "build":
            p.add_argument("--component", action="append", metavar="ID",
                           help="build only this component (repeatable)")
        p.set_defaults(fn=fn)
