"""Dependency-free reference forward kinematics for ``callform.assembly/1``.

Only the standard library is used so this file can be read (or ported) on its own.
Normative semantics live in docs/assembly.md. Conventions: Callform coordinates
(right-handed, Z up, +X forward), metres, degrees, quaternions (x, y, z, w), matrices
are 4x4 row-major lists of lists acting on column vectors.
"""
import math

#: joint type -> ordered DOFs ``(name, unit)``
JOINT_DOFS = {
    "fixed": (),
    "revolute": (("angle", "deg"),),
    "prismatic": (("offset", "m"),),
    "cylindrical": (("angle", "deg"), ("offset", "m")),
    "spherical": (("rx", "deg"), ("ry", "deg"), ("rz", "deg")),
    "universal": (("rx", "deg"), ("ry", "deg")),
    "planar": (("x", "m"), ("y", "m"), ("angle", "deg")),
    "helical": (("angle", "deg"),),
    "free": (("x", "m"), ("y", "m"), ("z", "m"), ("rx", "deg"), ("ry", "deg"), ("rz", "deg")),
}
HANDEDNESS = ("right", "left")


class FKError(ValueError):
    pass


# ---- 4x4 helpers -------------------------------------------------------------
def identity():
    return [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def translation(x, y, z):
    m = identity()
    m[0][3], m[1][3], m[2][3] = float(x), float(y), float(z)
    return m


def rot_x(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    m = identity()
    m[1][1], m[1][2], m[2][1], m[2][2] = c, -s, s, c
    return m


def rot_y(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    m = identity()
    m[0][0], m[0][2], m[2][0], m[2][2] = c, s, -s, c
    return m


def rot_z(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    m = identity()
    m[0][0], m[0][1], m[1][0], m[1][1] = c, -s, s, c
    return m


def invert_rigid(m):
    r = [[m[j][i] for j in range(3)] for i in range(3)]
    p = [-sum(r[i][k] * m[k][3] for k in range(3)) for i in range(3)]
    return [r[0] + [p[0]], r[1] + [p[1]], r[2] + [p[2]], [0.0, 0.0, 0.0, 1.0]]


def quaternion_to_matrix(q, position=(0.0, 0.0, 0.0)):
    n = math.sqrt(sum(c * c for c in q))
    if n == 0:
        raise FKError("zero-length quaternion")
    x, y, z, w = (c / n for c in q)
    return [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), position[0]],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w), position[1]],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y), position[2]],
            [0.0, 0.0, 0.0, 1.0]]


def matrix_to_quaternion(m):
    """Rotation part -> unit quaternion (x, y, z, w) with w >= 0."""
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x, y, z = s / 4, (m[2][1] - m[1][2]) / s, (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        w, x, y, z = (m[2][1] - m[1][2]) / s, s / 4, (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        w, x, y, z = (m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s, s / 4, (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        w, x, y, z = (m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s, (m[1][2] + m[2][1]) / s, s / 4
    n = math.sqrt(x * x + y * y + z * z + w * w)
    q = [x / n, y / n, z / n, w / n]
    return [-c for c in q] if q[3] < 0 else q


def frame_matrix(frame):
    """``{"position": [3], "quaternion": [4]}`` (both optional) -> 4x4."""
    frame = frame or {}
    return quaternion_to_matrix(frame.get("quaternion", (0.0, 0.0, 0.0, 1.0)),
                                frame.get("position", (0.0, 0.0, 0.0)))


def pose(m):
    """4x4 -> ``{"position": [x, y, z], "quaternion": [x, y, z, w]}``."""
    return {"position": [m[0][3], m[1][3], m[2][3]], "quaternion": matrix_to_quaternion(m)}


# Callform (Z up, +X forward) -> glTF (Y up): (x, y, z) -> (x, z, -y). A proper rotation.
_G = [[1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, -1.0, 0.0, 0.0], [0.0, 0.0, 0.0, 1.0]]


def to_gltf(m):
    """Convert a Callform-coordinate transform to glTF (Y-up) coordinates: G * M * G^-1."""
    return mul(mul(_G, m), invert_rigid(_G))


# ---- joints -------------------------------------------------------------------
def _euler_zyx(rx, ry, rz):
    return mul(mul(rot_z(rz), rot_y(ry)), rot_x(rx))


def motion(joint, v):
    """Joint motion transform M(q) in the joint frame; ``v``: dof name -> value."""
    t = joint["type"]
    g = v.get
    if t == "fixed":
        return identity()
    if t == "revolute":
        return rot_z(g("angle", 0.0))
    if t == "prismatic":
        return translation(0, 0, g("offset", 0.0))
    if t == "cylindrical":
        return mul(rot_z(g("angle", 0.0)), translation(0, 0, g("offset", 0.0)))
    if t == "spherical":
        return _euler_zyx(g("rx", 0.0), g("ry", 0.0), g("rz", 0.0))
    if t == "universal":
        return mul(rot_x(g("rx", 0.0)), rot_y(g("ry", 0.0)))
    if t == "planar":
        return mul(translation(g("x", 0.0), g("y", 0.0), 0), rot_z(g("angle", 0.0)))
    if t == "helical":
        a = g("angle", 0.0)
        sign = -1.0 if joint.get("handedness", "right") == "left" else 1.0
        return mul(rot_z(a), translation(0, 0, sign * joint["pitch"] * a / 360.0))
    if t == "free":
        return mul(translation(g("x", 0.0), g("y", 0.0), g("z", 0.0)),
                   _euler_zyx(g("rx", 0.0), g("ry", 0.0), g("rz", 0.0)))
    raise FKError("unknown joint type %r" % (t,))


def joint_values(joint, override=None):
    """initial values merged with ``override``; unspecified DOFs are 0. Limits enforced."""
    dofs = [d for d, _ in JOINT_DOFS[joint["type"]]]
    out = {d: 0.0 for d in dofs}
    for src in (joint.get("initial") or {}, override or {}):
        for k, val in src.items():
            if k not in out:
                raise FKError("joint %r: type %s has no DOF %r" % (joint.get("id"), joint["type"], k))
            out[k] = float(val)
    for k, lim in (joint.get("limits") or {}).items():
        if not lim or k not in out:
            continue
        lo, hi = lim.get("min"), lim.get("max")
        if (lo is not None and out[k] < lo) or (hi is not None and out[k] > hi):
            raise FKError("joint %r: %s=%r outside limits [%s, %s]"
                          % (joint.get("id"), k, out[k], lo, hi))
    return out


def _port(ports, assembly, endpoint):
    name = endpoint.get("port")
    if name is None:
        return identity()
    comp = assembly["instances"][endpoint["instance"]]["component"]
    try:
        return frame_matrix(ports[comp][name])
    except KeyError:
        raise FKError("component %r has no port %r" % (comp, name))


def solve(assembly, ports, values=None):
    """World transforms (Callform coordinates) of every instance.

    ``ports``: ``{component_key: {port_name: {"position", "quaternion"}}}``.
    ``values``: optional ``{joint_id: {dof: value}}`` overriding ``initial``.
    Only ``joints`` drive transforms; ``constraints`` are ignored.
    Returns ``{instance_id: 4x4}``.
    """
    values = values or {}
    root = assembly["root"]
    world = {root: frame_matrix(assembly.get("root_transform"))}
    by_parent = {}
    for j in assembly.get("joints", []):
        by_parent.setdefault(j["parent"]["instance"], []).append(j)
    stack = [root]
    while stack:
        pid = stack.pop()
        for j in by_parent.get(pid, []):
            cid = j["child"]["instance"]
            if cid in world:
                raise FKError("instance %r reached twice (not a tree)" % cid)
            m = motion(j, joint_values(j, values.get(j["id"])))
            world[cid] = mul(mul(mul(world[pid], _port(ports, assembly, j["parent"])), m),
                             invert_rigid(_port(ports, assembly, j["child"])))
            stack.append(cid)
    missing = sorted(set(assembly["instances"]) - set(world))
    if missing:
        raise FKError("instances not reachable from root: %s" % ", ".join(missing))
    return world
