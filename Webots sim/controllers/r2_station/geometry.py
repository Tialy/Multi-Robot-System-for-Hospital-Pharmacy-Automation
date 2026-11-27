"""
geometry.py -- slot <-> station-local coordinate mapping.
==========================================================

Kept in its own module because three different things need the SAME answer to
"where is slot (r, c)?": the state machine that commands the gantry, the
headless simulator that checks the gantry went to the right place, and the
PROTO generator that lays the slots out in the first place.

If any two of those disagree, the station will look correct in one view and be
wrong in another -- which is the hardest class of bug to see.
"""

import math
from dataclasses import dataclass

import config as C


# ═══════════════════════════════════════════════════════════════════════
#  Slot addressing
# ═══════════════════════════════════════════════════════════════════════

R2 = "r2"
R3 = "r3"


@dataclass(frozen=True)
class Slot:
    """A grid address. `grid` is R2 or R3."""
    grid: str
    row: int
    col: int

    def __str__(self):
        return f"{self.grid}[{self.row},{self.col}]"


def grid_shape(grid: str):
    if grid == R2:
        return C.R2_GRID_ROWS, C.R2_GRID_COLS
    if grid == R3:
        return C.R3_GRID_ROWS, C.R3_GRID_COLS
    raise ValueError(f"unknown grid {grid!r}")


def all_slots(grid: str):
    rows, cols = grid_shape(grid)
    return [Slot(grid, r, c) for r in range(rows) for c in range(cols)]


def _centred_offsets(n, pitch):
    """Offsets of n slots spaced `pitch` apart, centred on zero."""
    span = (n - 1) * pitch
    return [i * pitch - span / 2.0 for i in range(n)]


def slot_xz(slot: Slot, dock_dx=0.0, dock_dz=0.0, dock_dyaw=0.0):
    """
    Station-local (x, z) of a slot's centre.

    For R3 slots the docking offset matters: R3 parks approximately, not
    exactly, so the caller passes the measured offset of the robot from its
    nominal dock pose and the slot positions rotate/translate with it. Getting
    this wrong is the single most likely cause of the gantry missing a
    container in the real world, so it is done properly here rather than
    assuming a perfect park.
    """
    if slot.grid == R2:
        xs = _centred_offsets(C.R2_GRID_ROWS, C.R2_SLOT_PITCH)
        zs = _centred_offsets(C.R2_GRID_COLS, C.R2_SLOT_PITCH)
        return C.R2_GRID_CX + xs[slot.row], C.R2_GRID_CZ + zs[slot.col]

    if slot.grid == R3:
        xs = _centred_offsets(C.R3_GRID_ROWS, C.R3_SLOT_PITCH)
        zs = _centred_offsets(C.R3_GRID_COLS, C.R3_SLOT_PITCH)
        # Slot position in R3's own frame...
        lx, lz = xs[slot.row], zs[slot.col]
        # ...rotated by R3's yaw error, then placed at its actual dock point.
        #
        # SIGN, CAREFULLY. The station works in raw Webots NUE coordinates,
        # so the ground plane is (x, z) with y up -- which is LEFT-handed when
        # you draw it on paper. A right-hand-rule rotation about +Y therefore
        # takes +Z toward +X:
        #
        #     x' =  x cos(t) + z sin(t)
        #     z' = -x sin(t) + z cos(t)
        #
        # The textbook 2D form (x cos - z sin, x sin + z cos) is the mirror of
        # this and rotates the grid the WRONG WAY, which does not cancel a yaw
        # error -- it doubles it. Small enough to look like sloppy placement
        # rather than a sign bug, which is what makes it worth writing down.
        ca, sa = math.cos(dock_dyaw), math.sin(dock_dyaw)
        rx = lx * ca + lz * sa
        rz = -lx * sa + lz * ca
        return (C.R3_DOCK_CX + dock_dx + rx,
                C.R3_DOCK_CZ + dock_dz + rz)

    raise ValueError(f"unknown grid {slot.grid!r}")


def deck_y(grid: str) -> float:
    """Y of the surface a container stands on, for this grid."""
    return C.R2_DECK_Y if grid == R2 else C.R3_DECK_Y


def latch_y(grid: str) -> float:
    """Y at which the gantry head meets a container's top face in this grid."""
    return deck_y(grid) + C.CONTAINER_TOP


def lift_for_y(target_y: float) -> float:
    """
    Convert an absolute Y to a lift-axis extension.

    The lift hangs from the rail and extends DOWNWARD, so extension grows as Y
    falls. Every off-by-a-sign bug in a gantry lives in this conversion, which
    is why it is one function used everywhere instead of arithmetic sprinkled
    through the state machine.
    """
    return C.GANTRY_RAIL_Y - target_y


def lift_for_slot(slot: Slot) -> float:
    return lift_for_y(latch_y(slot.grid))


def gantry_reaches(x: float, z: float) -> bool:
    return (C.GANTRY_X_MIN - 1e-9 <= x <= C.GANTRY_X_MAX + 1e-9 and
            C.GANTRY_Z_MIN - 1e-9 <= z <= C.GANTRY_Z_MAX + 1e-9)


def slot_polar(slot: Slot):
    """
    Where the turntable must point, and how far the belt must extend, to
    discharge into `slot`.

    Returns (theta, reach): theta in radians about the turntable axis, reach
    as the DISCHARGE POINT's distance from that axis. The belt's own length is
    not in this number -- the mechanism converts it once, in one place.

    The turntable sits exactly under the funnel, so r = 0 is where an item
    lands. Every slot is somewhere out along a radius from there.
    """
    x, z = slot_xz(slot)
    dx, dz = x - C.TURNTABLE_X, z - C.TURNTABLE_Z
    return math.atan2(dz, dx), math.hypot(dx, dz)


def conveyor_reaches(x: float, z: float) -> bool:
    """Can the rotating platform discharge at this station-local point?"""
    dx, dz = x - C.TURNTABLE_X, z - C.TURNTABLE_Z
    theta, reach = math.atan2(dz, dx), math.hypot(dx, dz)
    return (C.TURNTABLE_MIN - 1e-9 <= theta <= C.TURNTABLE_MAX + 1e-9 and
            C.REACH_MIN - 1e-9 <= reach <= C.REACH_MAX + 1e-9)


def reachability_report():
    """
    Which slots can the gantry actually reach, and which grid cells can the
    conveyor discharge into?

    Run this whenever you change a dimension in config.py. A gantry rail that
    is 2 cm too short is invisible in the world file and obvious here.
    """
    lines = []
    bad = 0
    for grid in (R2, R3):
        for slot in all_slots(grid):
            x, z = slot_xz(slot)
            ok = gantry_reaches(x, z)
            lift = lift_for_slot(slot)
            ok_lift = 0.0 <= lift <= C.GANTRY_LIFT_MAX
            if not (ok and ok_lift):
                bad += 1
            lines.append(
                f"  {slot}  x={x:+.3f} z={z:+.3f} lift={lift:.3f}  "
                f"{'ok' if ok and ok_lift else 'OUT OF RANGE'}")
    for slot in all_slots(R2):
        x, z = slot_xz(slot)
        if not conveyor_reaches(x, z):
            bad += 1
            th, rr = slot_polar(slot)
            lines.append(f"  turntable cannot reach {slot}: needs "
                         f"{math.degrees(th):+.1f} deg at r={rr:.3f} "
                         f"(limits {math.degrees(C.TURNTABLE_MIN):+.0f}.."
                         f"{math.degrees(C.TURNTABLE_MAX):+.0f} deg, "
                         f"{C.REACH_MIN:.3f}..{C.REACH_MAX:.3f} m)")
    return bad, "\n".join(lines)
