"""Project manifest (callform.toml) parsing, discovery and path resolution."""
import os

try:  # Python >= 3.11
    import tomllib as _toml
except ImportError:  # pragma: no cover
    import tomli as _toml

MANIFEST_NAME = "callform.toml"
DEFAULT_MODE = "preview"
SKIP_DIRS = {".git", ".hg", ".svn", "__pycache__", "node_modules", ".venv", "venv",
             "env", ".tox", ".nox", ".mypy_cache", ".pytest_cache", ".ruff_cache",
             ".idea", ".vscode", "dist", "site-packages", ".eggs"}
ARTIFACT_KEYS = ("model", "metadata", "preview")
DEFAULT_REQUIRED = {"preview": ("model", "metadata")}
FALLBACK_REQUIRED = ("model", "metadata", "preview")  # non-preview modes


class ManifestError(Exception):
    def __init__(self, code, message, path=None):
        Exception.__init__(self, message)
        self.code, self.message, self.path = code, message, path

    def to_dict(self):
        d = {"code": self.code, "message": self.message}
        if self.path:
            d["path"] = self.path
        return d


class Project:
    def __init__(self, manifest, name, version, modes, artifacts):
        self.manifest = manifest
        self.dir = os.path.dirname(manifest)
        self.name, self.version = name, version
        self.modes, self.artifacts = modes, artifacts  # modes: name -> dict

    def default_output(self, mode):
        return os.path.join(self.dir, "build", mode)

    def required(self, mode):
        return list(self.modes[mode]["required"])

    def artifact_paths(self, output):
        return {k: os.path.join(output, v) for k, v in self.artifacts.items()}


def _str_list(v):
    return isinstance(v, list) and v and all(isinstance(x, str) and x for x in v)


def load_manifest(path):
    path = os.path.abspath(path)
    try:
        with open(path, "rb") as f:
            data = _toml.load(f)
    except OSError as e:
        raise ManifestError("manifest_unreadable", str(e), path)
    except _toml.TOMLDecodeError as e:
        raise ManifestError("manifest_invalid", "invalid TOML: %s" % e, path)

    def bad(msg):
        return ManifestError("manifest_invalid", msg, path)

    proj = data.get("project", {})
    if not isinstance(proj, dict):
        raise bad("[project] must be a table")
    name = proj.get("name", os.path.basename(os.path.dirname(path)))
    version = proj.get("version", 1)
    if not isinstance(name, str) or not name:
        raise bad("project.name must be a non-empty string")
    if version != 1 or isinstance(version, bool):
        raise bad("project.version must be 1 (unsupported: %r)" % (version,))

    arts = data.get("artifacts")
    if not isinstance(arts, dict):
        raise bad("[artifacts] table is required")
    for k, v in arts.items():
        if k not in ARTIFACT_KEYS:
            raise bad("unknown artifact %r (expected %s)" % (k, ", ".join(ARTIFACT_KEYS)))
        if not isinstance(v, str) or not v:
            raise bad("artifacts.%s must be a non-empty string" % k)
    if "metadata" not in arts:
        raise bad("artifacts.metadata is required")
    # Compositions have no geometry of their own; a declared model must be built.
    mandatory = {"model", "metadata"} & set(arts)

    builds = data.get("build")
    if not isinstance(builds, dict) or not builds:
        raise bad("at least one [build.<mode>] table is required")
    modes = {}
    for mode, spec in builds.items():
        if not isinstance(spec, dict):
            raise bad("build.%s must be a table" % mode)
        if not _str_list(spec.get("command")):
            raise bad("build.%s.command must be a non-empty array of strings" % mode)
        default = [k for k in DEFAULT_REQUIRED.get(mode, FALLBACK_REQUIRED)
                   if k != "model" or k in arts]
        req = spec.get("required", default)
        if (not isinstance(req, (list, tuple)) or any(r not in arts for r in req)
                or not mandatory <= set(req)):
            raise bad("build.%s.required must list declared artifacts incl. metadata and any model"
                      % mode)
        cwd = spec.get("cwd", ".")
        if not isinstance(cwd, str):
            raise bad("build.%s.cwd must be a string" % mode)
        modes[mode] = {"command": list(spec["command"]), "cwd": cwd, "required": list(req)}
    if DEFAULT_MODE not in modes:
        raise bad("build.%s is required (default mode)" % DEFAULT_MODE)
    return Project(path, name, version, modes, dict(arts))


def resolve_manifest(target):
    """Accept project directory or manifest path; return manifest path."""
    target = os.path.abspath(target or ".")
    if os.path.isdir(target):
        target = os.path.join(target, MANIFEST_NAME)
    if not os.path.isfile(target):
        raise ManifestError("manifest_not_found", "no %s at %s" % (MANIFEST_NAME, target),
                            target)
    return target


def discover(root="."):
    """Return (projects, errors), sorted by path. Never builds anything."""
    root = os.path.abspath(root)
    if not os.path.isdir(root):
        raise ManifestError("root_not_found", "not a directory: %s" % root, root)
    found = []
    for dp, dns, fns in os.walk(root):
        dns[:] = sorted(d for d in dns if d not in SKIP_DIRS and not d.endswith(".egg-info"))
        if MANIFEST_NAME in fns:
            found.append(os.path.join(dp, MANIFEST_NAME))
    found.sort()
    projects, errors = [], []
    for m in found:
        try:
            projects.append(load_manifest(m))
        except ManifestError as e:
            errors.append(e.to_dict())
    return projects, errors
