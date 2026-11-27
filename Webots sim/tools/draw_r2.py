#!/usr/bin/env python3
"""
draw_r2.py — draw R2 from the PROTO, not from memory.
=============================================================================

    python3 tools/draw_r2.py                 # whole robot, 3 views
    python3 tools/draw_r2.py --only conveyor # just the turntable assembly

WHY THIS EXISTS

The user reported "the base is vertical instead of horizontal". My static
measurement of the same PROTO said the turntable's axis is (0, 1, 0) — dead
flat. One of us was reading the file wrong, and the way to settle that is not
a third opinion: it is to parse the PROTO the way Webots does, accumulate the
transforms down every branch including the joints, and DRAW what comes out.

So this is a small VRML reader for the subset R2SortingStation.proto actually
uses (Transform / Pose / Solid / Group / Shape / HingeJoint / SliderJoint /
Box / Cylinder / Sphere / IndexedFaceSet), plus an orthographic projector. It
reports, for every primitive, where its local axes point in the ROBOT frame,
and flags any Cylinder whose axis is not within 5 degrees of vertical or of a
horizontal axis — because "on edge when it should be flat" is exactly the
class of bug being chased.

It is a measuring instrument. It renders SVG so nothing needs installing.
"""

import argparse
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PROTO = os.path.join(ROOT, "protos", "R2SortingStation.proto")


# ── matrices ──────────────────────────────────────────────────────────────
def ident():
    return [[1.0, 0, 0, 0], [0, 1.0, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]]


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)]
            for i in range(4)]


def apply(m, p):
    x, y, z = p
    return tuple(m[i][0] * x + m[i][1] * y + m[i][2] * z + m[i][3]
                 for i in range(3))


def rot_dir(m, v):
    """Rotate a direction — no translation."""
    x, y, z = v
    return tuple(m[i][0] * x + m[i][1] * y + m[i][2] * z for i in range(3))


def trans(t):
    m = ident()
    m[0][3], m[1][3], m[2][3] = t
    return m


def axis_angle(r):
    """Webots rotation field: ax ay az angle (radians)."""
    ax, ay, az, ang = r
    n = math.sqrt(ax * ax + ay * ay + az * az)
    if n < 1e-12 or abs(ang) < 1e-15:
        return ident()
    ax, ay, az = ax / n, ay / n, az / n
    c, s, t = math.cos(ang), math.sin(ang), 1.0 - math.cos(ang)
    m = ident()
    m[0][0] = t * ax * ax + c
    m[0][1] = t * ax * ay - s * az
    m[0][2] = t * ax * az + s * ay
    m[1][0] = t * ax * ay + s * az
    m[1][1] = t * ay * ay + c
    m[1][2] = t * ay * az - s * ax
    m[2][0] = t * ax * az - s * ay
    m[2][1] = t * ay * az + s * ax
    m[2][2] = t * az * az + c
    return m


# The direction a Cylinder's axis points in its OWN local frame.
#
# The Webots docs say +Y. In this world it behaves as +Z, and three parts
# independently say so: the turntable disc (no rotation) renders on edge, the
# belt roller (rotation 1 0 0 1.5708) renders upright, and SkidBot's wheels
# carry no rotation and stand up and roll -- under the +Y reading they would
# be lying flat. Modelling it as +Y is what made this tool report the disc as
# level through three rounds of the user telling me it was not.
#
# If a future Webots build changes this, one constant moves and the drawings,
# the axis report and the clearance sweep all follow.
CYLINDER_LOCAL_AXIS = (0.0, 0.0, 1.0)


# ── the reader ────────────────────────────────────────────────────────────
TOKEN = re.compile(r'"[^"]*"|[\[\]{}]|[^\s\[\]{}]+')


class Node:
    def __init__(self, typ, defname=None):
        self.type = typ
        self.defname = defname
        self.fields = {}

    def __repr__(self):
        return "<%s %s>" % (self.type, self.defname or "")


def strip_comments(text):
    out = []
    for line in text.splitlines():
        q = False
        for i, ch in enumerate(line):
            if ch == '"':
                q = not q
            elif ch == "#" and not q:
                line = line[:i]
                break
        out.append(line)
    return "\n".join(out)


class Reader:
    def __init__(self, text):
        self.tok = TOKEN.findall(strip_comments(text))
        self.i = 0
        self.defs = {}

    def peek(self):
        return self.tok[self.i] if self.i < len(self.tok) else None

    def next(self):
        t = self.tok[self.i]
        self.i += 1
        return t

    def read_node(self):
        """Assumes the cursor is on a node type name (or DEF/USE)."""
        t = self.next()
        if t == "DEF":
            name = self.next()
            n = self.read_node()
            if n is not None:
                n.defname = name
                self.defs[name] = n
            return n
        if t == "USE":
            return self.defs.get(self.next())
        if t == "NULL":
            return None
        typ = t
        if self.peek() != "{":
            return Node(typ)                      # bare token, e.g. a keyword
        self.next()                               # '{'
        node = Node(typ)
        while True:
            t = self.peek()
            if t is None:
                break
            if t == "}":
                self.next()
                break
            field = self.next()
            node.fields[field] = self.read_value()
        return node

    def read_value(self):
        t = self.peek()
        # `translation IS translation` — a PROTO field mapped to the interface.
        # Two tokens, and missing this was why the first run of this reader
        # found zero primitives: it swallowed "IS" as a value and then read the
        # mapped field name as the NEXT field name, and every field after that
        # was shifted by one.
        if t == "IS":
            self.next()
            return ("IS", self.next())
        if t == "[":
            self.next()
            vals = []
            while self.peek() != "]":
                if self.peek() is None:
                    break
                vals.append(self.read_value())
            self.next()
            return vals
        # a node?  <Name> {   |   DEF n <Name> {   |   USE n
        if t in ("DEF", "USE", "NULL"):
            return self.read_node()
        if re.match(r"^[A-Z]", t) and self.tok[self.i + 1:self.i + 2] == ["{"]:
            return self.read_node()
        # otherwise a run of scalars, up to the next field name / brace
        vals = []
        while True:
            t = self.peek()
            if t is None or t in ("}", "]", "["):
                break
            if re.match(r"^-?[\d.]", t) or t in ("TRUE", "FALSE") \
                    or t.startswith('"'):
                self.next()
                if t == "TRUE":
                    vals.append(True)
                elif t == "FALSE":
                    vals.append(False)
                elif t.startswith('"'):
                    vals.append(t.strip('"'))
                else:
                    try:
                        vals.append(float(t))
                    except ValueError:
                        vals.append(t)
                continue
            # a node type followed by '{' means this scalar run is over only
            # if we have not consumed anything yet
            if not vals and re.match(r"^[A-Za-z]", t):
                self.next()
                vals.append(t)
                continue
            break
        if len(vals) == 1:
            return vals[0]
        return vals


def nums(v, n, default):
    if isinstance(v, list) and len(v) >= n:
        try:
            return [float(x) for x in v[:n]]
        except (TypeError, ValueError):
            return list(default)
    return list(default)


# ── walk ──────────────────────────────────────────────────────────────────
POSE = ("Transform", "Pose", "Solid", "Robot", "Group")
JOINTS = ("HingeJoint", "SliderJoint", "Hinge2Joint", "BallJoint")


class Prim:
    def __init__(self, kind, m, dims, path, extra=""):
        self.kind, self.m, self.dims, self.path, self.extra = \
            kind, m, dims, path, extra
        self.origin = apply(m, (0, 0, 0))
        self.ux = rot_dir(m, (1, 0, 0))
        self.uy = rot_dir(m, (0, 1, 0))
        self.uz = rot_dir(m, (0, 0, 1))
        # For a Cylinder this is the axis of revolution; for anything else it
        # is just the local +Y, which is what the box report wants.
        self.axis = (rot_dir(m, CYLINDER_LOCAL_AXIS) if kind == "Cylinder"
                     else self.uy)


def walk(node, m, path, out, joint_positions):
    if node is None or not isinstance(node, Node):
        return
    typ = node.type

    if typ in JOINTS:
        jp = node.fields.get("jointParameters")
        anchor = (0.0, 0.0, 0.0)
        axis = (1.0, 0.0, 0.0) if typ == "SliderJoint" else (1.0, 0.0, 0.0)
        pos = 0.0
        if isinstance(jp, Node):
            anchor = tuple(nums(jp.fields.get("anchor"), 3, (0, 0, 0)))
            axis = tuple(nums(jp.fields.get("axis"), 3, axis))
            p = jp.fields.get("position")
            pos = float(p) if isinstance(p, (int, float)) else 0.0
        # allow an override so we can draw the mechanism at any pose
        name = None
        for dev in (node.fields.get("device") or []):
            if isinstance(dev, Node) and isinstance(
                    dev.fields.get("name"), str):
                name = dev.fields["name"]
                break
        if name in joint_positions:
            pos = joint_positions[name]

        if typ == "SliderJoint":
            # JointParameters has no anchor — a slider just translates
            # along its axis by `position`.
            n = math.sqrt(sum(c * c for c in axis)) or 1.0
            jm = trans([axis[i] / n * pos for i in range(3)])
        else:
            jm = mul(trans(anchor),
                     mul(axis_angle(list(axis) + [pos]),
                         trans([-anchor[i] for i in range(3)])))
        ep = node.fields.get("endPoint")
        walk(ep, mul(m, jm), path + "/" + (name or typ), out, joint_positions)
        return

    if typ in POSE:
        t = nums(node.fields.get("translation"), 3, (0, 0, 0))
        r = nums(node.fields.get("rotation"), 4, (0, 0, 1, 0))
        local = mul(trans(t), axis_angle(r))
        m = mul(m, local)
        label = node.fields.get("name")
        label = label if isinstance(label, str) else (node.defname or typ)
        here = path + "/" + label
        kids = node.fields.get("children") or []
        if isinstance(kids, Node):
            kids = [kids]
        for k in kids:
            walk(k, m, here, out, joint_positions)
        return

    if typ == "Shape":
        g = node.fields.get("geometry")
        if isinstance(g, Node):
            if g.type == "Box":
                out.append(Prim("Box", m,
                                nums(g.fields.get("size"), 3, (0.1, 0.1, 0.1)),
                                path))
            elif g.type == "Cylinder":
                rad = g.fields.get("radius")
                hgt = g.fields.get("height")
                out.append(Prim("Cylinder", m,
                                [float(rad) if isinstance(rad, (int, float))
                                 else 1.0,
                                 float(hgt) if isinstance(hgt, (int, float))
                                 else 2.0], path))
            elif g.type == "Sphere":
                rad = g.fields.get("radius")
                out.append(Prim("Sphere", m,
                                [float(rad) if isinstance(rad, (int, float))
                                 else 1.0], path))
        return

    # anything else with children (Group-like) — recurse anyway
    kids = node.fields.get("children")
    if kids:
        if isinstance(kids, Node):
            kids = [kids]
        for k in kids:
            walk(k, m, path, out, joint_positions)


_ROOT = None


def load(joint_positions=None):
    """
    Parse once, walk many. The clearance sweep below asks for several hundred
    poses; re-reading and re-tokenising a 31 kB PROTO for each of them made a
    2-second check out of a 0.05-second one.
    """
    global _ROOT
    if _ROOT is not None:
        prims = []
        walk(_ROOT, ident(), "", prims, joint_positions or {})
        return _ROOT, prims
    text = open(PROTO).read()
    r = Reader(text)
    # skip to the PROTO body: PROTO Name [ ... ] { Robot { ... } }
    while r.peek() is not None and r.peek() != "PROTO":
        r.next()
    r.next()                                     # PROTO
    r.next()                                     # name
    assert r.next() == "[", "expected the interface bracket"
    depth = 1
    while depth:
        t = r.next()
        if t == "[":
            depth += 1
        elif t == "]":
            depth -= 1
    assert r.next() == "{", "expected the PROTO body brace"
    root = r.read_node()                         # the Robot
    _ROOT = root
    prims = []
    walk(root, ident(), "", prims, joint_positions or {})
    return root, prims


# ── clearance ─────────────────────────────────────────────────────────────
def sat_gap(a, b):
    """
    Exact separation between two oriented boxes, in metres. Positive is a gap;
    negative means they interpenetrate by that much.

    Axis-aligned bounding boxes are not good enough here. The turntable's slide
    rails are 290 mm long and swing through 76 degrees, so their AABB is far
    larger than the rail: an AABB test reported an 18 mm clash with a gantry
    post that the separating-axis test then measured as a 9.5 mm GAP. Close
    calls on rotating parts have to be done properly or not at all.
    """
    A, B = [a.ux, a.uy, a.uz], [b.ux, b.uy, b.uz]
    cand = list(A) + list(B)
    for u in A:
        for v in B:
            c = (u[1] * v[2] - u[2] * v[1],
                 u[2] * v[0] - u[0] * v[2],
                 u[0] * v[1] - u[1] * v[0])
            n = math.sqrt(sum(t * t for t in c))
            if n > 1e-9:
                cand.append(tuple(t / n for t in c))
    pa, pb = corners_box(a), corners_box(b)
    best = -1e9
    for ax in cand:
        sa = [sum(q[i] * ax[i] for i in range(3)) for q in pa]
        sb = [sum(q[i] * ax[i] for i in range(3)) for q in pb]
        best = max(best, max(min(sa) - max(sb), min(sb) - max(sa)))
    return best


def sweep_clearance(moving="turntable", skip=("funnel",),
                    ranges=None, steps=(25, 9)):
    """
    Drive the conveyor through its whole envelope and return the tightest
    clearance against every static box on R2, as (gap_m, description).
    """
    import config as C                                          # noqa: E402
    if ranges is None:
        ranges = {"turntable_motor": (C.TURNTABLE_MIN, C.TURNTABLE_MAX),
                  "conveyor_reach_motor": (C.REACH_MIN, C.REACH_MAX)}
    _root, base = load()
    static = [p for p in base if p.kind == "Box"
              and moving not in p.path.lower()
              and not any(s in p.path.lower() for s in skip)]

    # Prune first. The assembly sweeps inside a known cylinder about the
    # turntable axis, so any box that cannot touch that cylinder cannot touch
    # the conveyor at any pose, and running the separating-axis test against
    # all thirty-odd of them at every pose costs eight seconds for an answer
    # that is decided by three of them.
    _x0, probe = load({"turntable_motor": 0.0,
                       "conveyor_reach_motor": ranges[
                           "conveyor_reach_motor"][1]})
    mv = [p for p in probe if p.kind == "Box" and moving in p.path.lower()]
    cx = sum(p.origin[0] for p in mv) / len(mv)
    cz = sum(p.origin[2] for p in mv) / len(mv)
    span = max(math.hypot(q[0] - cx, q[2] - cz)
               for p in mv for q in corners_box(p))
    ylo = min(q[1] for p in mv for q in corners_box(p))
    yhi = max(q[1] for p in mv for q in corners_box(p))

    def near(s):
        pts = corners_box(s)
        if min(q[1] for q in pts) > yhi + 0.02 or \
                max(q[1] for q in pts) < ylo - 0.02:
            return False
        return min(math.hypot(q[0] - cx, q[2] - cz) for q in pts) < span + 0.05
    static = [s for s in static if near(s)]
    (t0, t1), (r0, r1) = ranges["turntable_motor"], \
        ranges["conveyor_reach_motor"]
    worst = None
    for k in range(steps[0]):
        th = t0 + (t1 - t0) * k / (steps[0] - 1.0)
        for j in range(steps[1]):
            rr = r0 + (r1 - r0) * j / (steps[1] - 1.0)
            _x, pr = load({"turntable_motor": th, "conveyor_reach_motor": rr})
            for m in [p for p in pr
                      if p.kind == "Box" and moving in p.path.lower()]:
                for s in static:
                    g = sat_gap(m, s)
                    if worst is None or g < worst[0]:
                        worst = (g, "at %+.1f deg / reach %.3f, a %s part vs "
                                    "a %s box at (%+.3f %+.3f %+.3f)"
                                 % (math.degrees(th), rr,
                                    "x".join("%.0f" % (d * 1000)
                                             for d in m.dims),
                                    "x".join("%.0f" % (d * 1000)
                                             for d in s.dims), *s.origin))
    return worst


# ── reporting ─────────────────────────────────────────────────────────────
def classify(v):
    """Name the world direction a unit vector points, in a Y-up frame."""
    best, name = -2.0, "?"
    for n, a in (("+X", (1, 0, 0)), ("-X", (-1, 0, 0)),
                 ("+Y up", (0, 1, 0)), ("-Y down", (0, -1, 0)),
                 ("+Z", (0, 0, 1)), ("-Z", (0, 0, -1))):
        d = sum(v[i] * a[i] for i in range(3))
        if d > best:
            best, name = d, n
    return name, math.degrees(math.acos(max(-1.0, min(1.0, best))))


def report(prims, only=None):
    print("=" * 78)
    print("R2 primitives, in the ROBOT frame (Y is up)")
    print("=" * 78)
    bad = 0
    for p in prims:
        if only and only not in p.path.lower():
            continue
        if p.kind == "Cylinder":
            name, err = classify(p.axis)
            flat = name.startswith("+Y") or name.startswith("-Y")
            tag = "FLAT (disc)" if flat else "ON EDGE"
            print("  Cylinder r=%.3f h=%.3f at (%+.3f %+.3f %+.3f)  "
                  "axis -> %-8s %-11s  %s"
                  % (p.dims[0], p.dims[1], p.origin[0], p.origin[1],
                     p.origin[2], name, tag, p.path))
            if err > 5.0:
                bad += 1
                print("       !! axis is %.1f deg off every cardinal "
                      "direction" % err)
        elif p.kind == "Box":
            sx, sy, sz = p.dims
            e = [("x", sx, p.ux), ("y", sy, p.uy), ("z", sz, p.uz)]
            longest = max(e, key=lambda q: q[1])
            name, err = classify(longest[2])
            print("  Box  %5.3f x %5.3f x %5.3f at (%+.3f %+.3f %+.3f)  "
                  "long axis -> %-8s  %s"
                  % (sx, sy, sz, p.origin[0], p.origin[1], p.origin[2],
                     name, p.path))
            if err > 5.0:
                bad += 1
                print("       !! %.1f deg off cardinal" % err)
    print("-" * 78)
    print("  %d primitive(s) shown, %d off-axis" % (
        sum(1 for p in prims if not only or only in p.path.lower()), bad))
    return bad


# ── drawing ───────────────────────────────────────────────────────────────
def corners_box(p):
    sx, sy, sz = [d / 2.0 for d in p.dims]
    pts = []
    for ix in (-1, 1):
        for iy in (-1, 1):
            for iz in (-1, 1):
                pts.append(apply(p.m, (ix * sx, iy * sy, iz * sz)))
    return pts


def outline(p):
    """A convex-ish point cloud good enough for a silhouette."""
    if p.kind == "Box":
        return corners_box(p)
    if p.kind == "Cylinder":
        r, h = p.dims[0], p.dims[1] / 2.0
        ax = CYLINDER_LOCAL_AXIS
        # two unit vectors spanning the disc's plane, whatever the axis is
        seed = (1.0, 0.0, 0.0) if abs(ax[0]) < 0.9 else (0.0, 1.0, 0.0)
        u = (ax[1] * seed[2] - ax[2] * seed[1],
             ax[2] * seed[0] - ax[0] * seed[2],
             ax[0] * seed[1] - ax[1] * seed[0])
        n = math.sqrt(sum(t * t for t in u)) or 1.0
        u = tuple(t / n for t in u)
        v = (ax[1] * u[2] - ax[2] * u[1],
             ax[2] * u[0] - ax[0] * u[2],
             ax[0] * u[1] - ax[1] * u[0])
        pts = []
        for k in range(16):
            a = 2 * math.pi * k / 16.0
            c, s = r * math.cos(a), r * math.sin(a)
            for e in (-1, 1):
                pts.append(apply(p.m, tuple(u[i] * c + v[i] * s
                                            + ax[i] * e * h
                                            for i in range(3))))
        return pts
    if p.kind == "Sphere":
        r = p.dims[0]
        return [apply(p.m, (dx * r, dy * r, dz * r))
                for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)]
    return []


def hull(pts):
    pts = sorted(set((round(x, 6), round(y, 6)) for x, y in pts))
    if len(pts) < 3:
        return pts

    def cross(o, a, b):
        return ((a[0] - o[0]) * (b[1] - o[1])
                - (a[1] - o[1]) * (b[0] - o[0]))
    lo = []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    up = []
    for p in reversed(pts):
        while len(up) >= 2 and cross(up[-2], up[-1], p) <= 0:
            up.pop()
        up.append(p)
    return lo[:-1] + up[:-1]


VIEWS = (("side elevation  (looking along +Z: X right, Y up)", 0, 1, 1),
         ("front elevation (looking along -X: Z right, Y up)", 2, 1, 1),
         ("plan            (looking down:  X right, Z up)", 0, 2, 1))


def draw(prims, path, only=None, title=""):
    sel = [p for p in prims if not only or only in p.path.lower()]
    panels = []
    for name, ia, ib, _ in VIEWS:
        shapes = []
        for p in sel:
            pts = [(q[ia], q[ib]) for q in outline(p)]
            if len(pts) >= 3:
                shapes.append((hull(pts), p))
        panels.append((name, shapes))

    PAD, W, GAP = 46, 430, 26
    svg = []
    tot_w = PAD * 2 + W * 3 + GAP * 2
    tot_h = PAD * 2 + W + 40
    svg.append('<svg xmlns="http://www.w3.org/2000/svg" width="%d" '
               'height="%d" viewBox="0 0 %d %d">' % (tot_w, tot_h,
                                                     tot_w, tot_h))
    svg.append('<rect x="0" y="0" width="%d" height="%d" '
               'fill="#fbfbfd"/>' % (tot_w, tot_h))
    svg.append('<text x="%d" y="26" font-family="monospace" font-size="15" '
               'fill="#111">%s</text>' % (PAD, title))

    allpts = [q for _, shapes in panels for h, _ in shapes for q in h]
    for n, (name, shapes) in enumerate(panels):
        ox = PAD + n * (W + GAP)
        oy = PAD + 16
        pts = [q for h, _ in shapes for q in h]
        if not pts:
            continue
        xs = [q[0] for q in pts]
        ys = [q[1] for q in pts]
        span = max(max(xs) - min(xs), max(ys) - min(ys), 1e-6) * 1.08
        cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
        s = W / span

        def T(q):
            return (ox + W / 2 + (q[0] - cx) * s,
                    oy + W / 2 - (q[1] - cy) * s)

        svg.append('<rect x="%d" y="%d" width="%d" height="%d" fill="#fff" '
                   'stroke="#ccd" rx="4"/>' % (ox, oy, W, W))
        svg.append('<text x="%d" y="%d" font-family="monospace" '
                   'font-size="11" fill="#334">%s</text>'
                   % (ox + 4, oy - 5, name))
        # grid at 100 mm, and the floor / ground line
        g0 = math.floor((cy - span / 2) * 10) / 10.0
        while g0 <= cy + span / 2:
            y = T((cx, g0))[1]
            heavy = abs(g0) < 1e-9
            svg.append('<line x1="%d" y1="%.1f" x2="%d" y2="%.1f" '
                       'stroke="%s" stroke-width="%s"/>'
                       % (ox, y, ox + W, y,
                          "#5a5" if heavy else "#eef",
                          "1.4" if heavy else "0.8"))
            if heavy:
                svg.append('<text x="%d" y="%.1f" font-family="monospace" '
                           'font-size="10" fill="#5a5">0</text>'
                           % (ox + W - 26, y - 3))
            g0 = round(g0 + 0.1, 6)
        h0 = math.floor((cx - span / 2) * 10) / 10.0
        while h0 <= cx + span / 2:
            x = T((h0, cy))[0]
            svg.append('<line x1="%.1f" y1="%d" x2="%.1f" y2="%d" '
                       'stroke="%s" stroke-width="0.8"/>'
                       % (x, oy, x, oy + W,
                          "#5a5" if abs(h0) < 1e-9 else "#eef"))
            h0 = round(h0 + 0.1, 6)

        for h, p in shapes:
            col = "#8899aa"
            if "turntable" in p.path.lower():
                col = "#c85"
            if "belt" in p.path.lower():
                col = "#d33"
            if "funnel" in p.path.lower():
                col = "#39a"
            if "head" in p.path.lower() or "gantry" in p.path.lower():
                col = "#77c"
            d = " ".join("%.1f,%.1f" % T(q) for q in h)
            svg.append('<polygon points="%s" fill="%s" fill-opacity="0.30" '
                       'stroke="%s" stroke-width="1"/>' % (d, col, col))
        svg.append('<text x="%d" y="%d" font-family="monospace" '
                   'font-size="10" fill="#889">grid 100 mm</text>'
                   % (ox + 6, oy + W - 6))
    svg.append('</svg>')
    open(path, "w").write("\n".join(svg))
    return len(allpts)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default=None,
                    help="substring of the node path, e.g. conveyor")
    ap.add_argument("--out", default=os.path.join(ROOT, "data", "r2_views.svg"))
    ap.add_argument("--at", default="",
                    help="joint poses, e.g. turntable_motor=0.5,"
                         "conveyor_reach_motor=0.30")
    args = ap.parse_args()

    jp = {}
    for part in filter(None, args.at.split(",")):
        k, v = part.split("=")
        jp[k.strip()] = float(v)

    root, prims = load(jp)
    print("parsed %s: %d primitives" % (os.path.basename(PROTO), len(prims)))
    if jp:
        print("drawn at: " + ", ".join("%s=%.3f" % kv for kv in jp.items()))
    bad = report(prims, args.only)
    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    draw(prims, args.out, args.only,
         "R2 %s — from protos/R2SortingStation.proto%s"
         % (args.only or "complete", (" at " + args.at) if args.at else ""))
    print("wrote " + args.out)
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
