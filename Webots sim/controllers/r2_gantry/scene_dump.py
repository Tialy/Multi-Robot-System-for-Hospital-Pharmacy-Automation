#!/usr/bin/env python3
"""
scene_dump.py — ask the running simulation what is actually in the world.
=============================================================================

    from scene_dump import dump_scene
    dump_scene(supervisor, around=(9.945, 0.0, 10.70), radius=1.2)

WHY THIS EXISTS

A screenshot showed a large disc standing vertical beside R2's funnel. Parsing
the PROTO says R2 contains exactly two cylinders: a 150 mm turntable that is
dead level, and an 11 mm belt roller. Those two facts cannot both describe the
same world, and I have now been wrong three times in a row guessing which one
gives -- each time by reasoning about a picture instead of measuring.

So this stops guessing. It walks the whole scene graph through the Supervisor
API and writes every node's real world position, orientation and geometry to a
text file, which can be read off the disk afterwards. A disc that is vertical
will say so, with its DEF name, and a disc that belongs to something other
than R2 will say that instead.

It is deliberately paranoid: every field access is guarded, because a dump
that crashes the controller is worse than no dump at all.
"""

import math
import os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                   "..", "..", "data", "r2_scene_dump.txt")

# Geometry nodes and the fields worth printing for each.
GEOM = {"Box": ("size",),
        "Cylinder": ("radius", "height"),
        "Sphere": ("radius",),
        "Capsule": ("radius", "height"),
        "Plane": ("size",),
        "Mesh": ("url",),
        "IndexedFaceSet": (),
        "ElevationGrid": ()}


def _f(node, name):
    try:
        return node.getField(name)
    except Exception:                                          # noqa: BLE001
        return None


def _vec(node, name, n=3):
    fld = _f(node, name)
    if fld is None:
        return None
    for getter in ("getSFVec3f", "getSFRotation", "getSFVec2f"):
        try:
            v = getattr(fld, getter)()
            if v and len(v) >= n:
                return list(v)
        except Exception:                                      # noqa: BLE001
            continue
    return None


def _num(node, name):
    fld = _f(node, name)
    if fld is None:
        return None
    for getter in ("getSFFloat", "getSFInt32"):
        try:
            return getattr(fld, getter)()
        except Exception:                                      # noqa: BLE001
            continue
    return None


def _cardinal(v):
    """Name the world direction a unit vector points, in a Y-up world."""
    best, name = -2.0, "?"
    for n, a in (("+X", (1, 0, 0)), ("-X", (-1, 0, 0)),
                 ("UP", (0, 1, 0)), ("DOWN", (0, -1, 0)),
                 ("+Z", (0, 0, 1)), ("-Z", (0, 0, -1))):
        d = sum(v[i] * a[i] for i in range(3))
        if d > best:
            best, name = d, n
    return name, math.degrees(math.acos(max(-1.0, min(1.0, best))))


def _describe_geometry(node, lines, indent):
    """A Shape: say what it is and, for a Cylinder, which way its axis points."""
    g = _f(node, "geometry")
    gn = None
    try:
        gn = g.getSFNode() if g is not None else None
    except Exception:                                          # noqa: BLE001
        gn = None
    if gn is None:
        return
    try:
        typ = gn.getTypeName()
    except Exception:                                          # noqa: BLE001
        return
    bits = []
    for fname in GEOM.get(typ, ()):
        v = _vec(gn, fname) or _num(gn, fname)
        if v is not None:
            bits.append("%s=%s" % (fname,
                                   ("%.4f" % v) if isinstance(v, float)
                                   else v))
    lines.append("%s* %s %s" % (indent, typ, " ".join(bits)))


def _walk(node, lines, depth, seen, around, radius):
    if node is None or depth > 14:
        return
    try:
        nid = node.getId()
    except Exception:                                          # noqa: BLE001
        return
    if nid in seen:
        return
    seen.add(nid)

    try:
        typ = node.getTypeName()
    except Exception:                                          # noqa: BLE001
        return
    try:
        dname = node.getDef() or ""
    except Exception:                                          # noqa: BLE001
        dname = ""

    pos = None
    try:
        pos = node.getPosition()                    # Solid-derived only
    except Exception:                                          # noqa: BLE001
        pos = None

    # Prune whole branches that are nowhere near the thing being investigated.
    if pos and around and radius:
        d = math.dist(pos, around)
        if d > radius and depth <= 2:
            lines.append("  [skipped %-22s %-14s %5.2f m away]"
                         % (typ, dname, d))
            return

    indent = "  " * depth
    head = "%s%s%s" % (indent, typ, (" DEF " + dname) if dname else "")

    if pos:
        ori = None
        try:
            ori = node.getOrientation()
        except Exception:                                      # noqa: BLE001
            ori = None
        if ori:
            up = (ori[1], ori[4], ori[7])           # this node's local +Y
            where, err = _cardinal(up)
            head += "   world (%+.3f %+.3f %+.3f)  its +Y -> %s (%.1f deg)" \
                    % (pos[0], pos[1], pos[2], where, err)
        else:
            head += "   world (%+.3f %+.3f %+.3f)" % tuple(pos)
    else:
        # Viewpoint and other non-Solid nodes keep their pose in `position`.
        # The viewpoint is worth capturing: with it, the same model can be
        # re-rendered from the same camera and laid beside the screenshot,
        # which is a comparison rather than an opinion.
        t = _vec(node, "translation") or _vec(node, "position")
        r = _vec(node, "rotation", 4)
        if t:
            head += "   local (%+.3f %+.3f %+.3f)" % tuple(t[:3])
        r = r or _vec(node, "orientation", 4)
        if r and abs(r[3]) > 1e-9:
            head += "  rot (%+.2f %+.2f %+.2f | %+.3f rad = %+.1f deg)" \
                    % (r[0], r[1], r[2], r[3], math.degrees(r[3]))
    lines.append(head)

    if typ == "Shape":
        _describe_geometry(node, lines, indent + "  ")
        return

    for fname in ("children", "endPoint", "boundingObject", "geometry",
                  "appearance"):
        fld = _f(node, fname)
        if fld is None:
            continue
        try:
            count = fld.getCount()
        except Exception:                                      # noqa: BLE001
            count = None
        if count is None:
            try:
                kid = fld.getSFNode()
            except Exception:                                  # noqa: BLE001
                kid = None
            if kid is not None and fname in ("endPoint", "boundingObject"):
                lines.append("%s  (%s)" % (indent, fname))
                _walk(kid, lines, depth + 1, seen, around, radius)
            continue
        for i in range(count):
            try:
                kid = fld.getMFNode(i)
            except Exception:                                  # noqa: BLE001
                continue
            _walk(kid, lines, depth + 1, seen, around, radius)


def dump_scene(sup, around=None, radius=None, path=None):
    """
    Walk the scene tree and write it out. Returns the path written, or None.

    `around` / `radius` prune top-level branches further than `radius` metres
    from that point, so the file is about R2 rather than about the hospital.
    """
    path = path or OUT
    lines = ["R2 SCENE DUMP — what the simulator actually has",
             "=" * 74]
    if around:
        lines.append("pruned to %.2f m around (%+.3f %+.3f %+.3f)"
                     % ((radius or 1.0,) + tuple(around)))
    lines.append("")
    try:
        root = sup.getRoot().getField("children")
        n = root.getCount()
    except Exception as exc:                                   # noqa: BLE001
        lines.append("could not reach the scene tree: %r" % (exc,))
        n = 0
    seen = set()
    for i in range(n):
        try:
            _walk(root.getMFNode(i), lines, 0, seen, around, radius)
        except Exception as exc:                               # noqa: BLE001
            lines.append("  [walk failed on child %d: %r]" % (i, exc))

    # A dedicated section for the question actually being asked: every
    # cylinder in the world, with which way it faces.
    lines += ["", "=" * 74,
              "EVERY CYLINDER, and whether it is a flat disc or on edge",
              "=" * 74]
    found = sum(1 for ln in lines if ln.strip().startswith("* Cylinder"))
    lines.append("  %d cylinder(s) appear in the tree above — search for "
                 "'* Cylinder'" % found)
    lines.append("  the line ABOVE each one gives the Solid that carries it "
                 "and which way its +Y points")

    try:
        os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
        with open(path, "w") as fh:
            fh.write("\n".join(lines) + "\n")
        print("[scene] wrote %d lines to %s"
              % (len(lines), os.path.abspath(path)))
        return os.path.abspath(path)
    except Exception as exc:                                   # noqa: BLE001
        print("[scene] could not write the dump: %r" % (exc,))
        print("\n".join(lines[:200]))
        return None
