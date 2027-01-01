"""callform command line: discover / inspect / build. Independent of Blender."""
import argparse
import json
import os
import shutil
import subprocess
import sys
import time

from .manifest import (DEFAULT_MODE, MANIFEST_NAME, ManifestError, discover,
                       load_manifest, resolve_manifest)

EXIT_OK, EXIT_BUILD_FAILED, EXIT_USAGE = 0, 1, 2
SCHEMA = 1


def _out(obj):
    sys.stdout.write(json.dumps(obj, indent=2, sort_keys=False) + "\n")
    sys.stdout.flush()


def _artifact_info(project, output):
    res = {}
    for k, p in project.artifact_paths(output).items():
        res[k] = {"path": p, "exists": os.path.isfile(p)}
    return res


def _project_info(project, output=None):
    return {
        "name": project.name, "version": project.version,
        "manifest": project.manifest, "project_dir": project.dir,
        "default_mode": DEFAULT_MODE,
        "modes": {m: {"command": s["command"],
                      "cwd": os.path.normpath(os.path.join(project.dir, s["cwd"])),
                      "required": s["required"],
                      "output": project.default_output(m)}
                  for m, s in project.modes.items()},
    }


def _fail(args, err, code=EXIT_USAGE):
    if args.json:
        _out({"schema": SCHEMA, "ok": False, "error": err.to_dict()})
    else:
        sys.stderr.write("error: %s\n" % err.message)
    return code


def cmd_discover(args):
    try:
        projects, errors = discover(args.root)
    except ManifestError as e:
        return _fail(args, e)
    root = os.path.abspath(args.root)
    if args.json:
        _out({"schema": SCHEMA, "ok": True, "root": root,
              "projects": [_project_info(p) for p in projects], "errors": errors})
    else:
        for p in projects:
            print("%s\t%s" % (p.name, p.manifest))
        for e in errors:
            sys.stderr.write("malformed: %s: %s\n" % (e.get("path"), e["message"]))
        print("%d project(s), %d error(s)" % (len(projects), len(errors)))
    return EXIT_OK


def _load(args):
    return load_manifest(resolve_manifest(args.project))


def cmd_inspect(args):
    try:
        project = _load(args)
    except ManifestError as e:
        return _fail(args, e)
    info = _project_info(project)
    for m, d in info["modes"].items():
        d["artifacts"] = _artifact_info(project, d["output"])
    if args.json:
        _out(dict(schema=SCHEMA, ok=True, **info))
    else:
        print("%s (manifest v%s)\n  %s" % (project.name, project.version, project.manifest))
        for m, d in info["modes"].items():
            print("  mode %s%s: output %s" % (m, " (default)" if m == DEFAULT_MODE else "",
                                               d["output"]))
            for k, a in d["artifacts"].items():
                print("    %-8s %s %s" % (k, "ok     " if a["exists"] else "missing", a["path"]))
    return EXIT_OK


def _expand(arg, overrides, output):
    return arg.replace("{overrides}", overrides).replace("{output}", output)


def execute_build(project, mode, output, overrides, json_mode, seed=None):
    """Run one build mode; returns the build result document (without ``schema``)."""
    spec = project.modes[mode]
    # Stale-output handling: remove every declared artifact (and any previous
    # generated overrides file) so leftovers can never satisfy the check.
    os.makedirs(output, exist_ok=True)
    for p in project.artifact_paths(output).values():
        if os.path.isdir(p):
            shutil.rmtree(p, ignore_errors=True)
        elif os.path.lexists(p):
            os.remove(p)
    if overrides is None:
        overrides = os.path.join(output, "overrides.json")
        with open(overrides, "w", encoding="utf-8") as f:
            f.write("{}\n")
    argv = [_expand(a, overrides, output) for a in spec["command"]]
    cwd = os.path.normpath(os.path.join(project.dir, spec["cwd"]))

    # Generator stdout goes to stderr in JSON mode to keep stdout parseable.
    sys.stdout.flush()
    sys.stderr.flush()
    start = time.time()
    exit_status, error = None, None
    try:
        env = dict(os.environ, CALLFORM_SEED=str(seed)) if seed is not None else None
        proc = subprocess.Popen(argv, cwd=cwd, stdout=2 if json_mode else None, env=env)
        exit_status = proc.wait()
    except OSError as e:
        error = {"code": "command_failed_to_start", "message": str(e)}
    duration = round(time.time() - start, 3)

    arts = _artifact_info(project, output)
    missing = [k for k in spec["required"] if not arts[k]["exists"]]
    ok = error is None and exit_status == 0 and not missing
    if error is None and exit_status != 0:
        error = {"code": "command_failed", "message": "command exited with status %s" % exit_status}
    elif error is None and missing:
        error = {"code": "missing_artifacts",
                 "message": "required artifacts missing: %s" % ", ".join(missing)}
    return {"ok": ok, "project": project.name, "manifest": project.manifest,
            "mode": mode, "command": argv, "cwd": cwd, "output": output,
            "overrides": overrides, "exit_status": exit_status, "duration_seconds": duration,
            "artifacts": arts, "required": spec["required"], "missing": missing,
            "error": error}


def cmd_build(args):
    try:
        project = _load(args)
    except ManifestError as e:
        return _fail(args, e)
    mode = args.mode
    if mode not in project.modes:
        return _fail(args, ManifestError(
            "unknown_mode", "mode %r not defined (available: %s)"
            % (mode, ", ".join(sorted(project.modes))), project.manifest))
    spec = project.modes[mode]
    output = os.path.abspath(args.output) if args.output else project.default_output(mode)
    overrides = None
    if args.overrides:
        overrides = os.path.abspath(args.overrides)
        try:
            with open(overrides, "r", encoding="utf-8") as f:
                if not isinstance(json.load(f), dict):
                    raise ValueError("top level must be a JSON object")
        except (OSError, ValueError) as e:
            return _fail(args, ManifestError(
                "overrides_invalid", "cannot use overrides %s: %s" % (overrides, e), overrides))

    res = execute_build(project, mode, output, overrides, args.json, args.seed)
    if args.seed is not None:
        res["seed"] = args.seed
    ok, error, arts = res["ok"], res["error"], res["artifacts"]
    if args.json:
        _out(dict(schema=SCHEMA, **res))
    else:
        print("%s %s [%s] in %.2fs" % ("built" if ok else "FAILED", project.name, mode,
                                       res["duration_seconds"]))
        for k, a in arts.items():
            print("  %-8s %s %s" % (k, "ok     " if a["exists"] else "missing", a["path"]))
        if error:
            sys.stderr.write("error: %s\n" % error["message"])
    return EXIT_OK if ok else EXIT_BUILD_FAILED


def make_parser():
    p = argparse.ArgumentParser(prog="callform", description="Callform project tools")
    sub = p.add_subparsers(dest="cmd")
    d = sub.add_parser("discover", help="find %s files" % MANIFEST_NAME)
    d.add_argument("root", nargs="?", default=".")
    d.add_argument("--json", action="store_true")
    d.set_defaults(fn=cmd_discover)
    i = sub.add_parser("inspect", help="describe a project")
    i.add_argument("project", nargs="?", default=".")
    i.add_argument("--json", action="store_true")
    i.set_defaults(fn=cmd_inspect)
    b = sub.add_parser("build", help="run a project build mode")
    b.add_argument("project", nargs="?", default=".")
    b.add_argument("--mode", default=DEFAULT_MODE)
    b.add_argument("--overrides", metavar="FILE")
    b.add_argument("--seed", type=int, help="set CALLFORM_SEED for the generator")
    b.add_argument("--output", metavar="DIR")
    b.add_argument("--json", action="store_true")
    b.set_defaults(fn=cmd_build)
    from .assembly.cli import add_parser as add_assembly_parser
    add_assembly_parser(sub)
    from .assembly.component_cli import add_parser as add_component_parser
    add_component_parser(sub)
    return p


def main(argv=None):
    p = make_parser()
    args = p.parse_args(argv)  # argparse errors exit with 2
    if not getattr(args, "fn", None):
        p.print_help(sys.stderr)
        return EXIT_USAGE
    return args.fn(args)


if __name__ == "__main__":
    sys.exit(main())
