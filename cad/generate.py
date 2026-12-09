#!/usr/bin/env python3
"""
BalanceBot chassis generator (ESP32-S3 2-wheel balancer).

    python cad/generate.py

Writes cad/stl/*.stl, cad/preview/*.png and cad/design_notes.md.
Every dimension lives in cad/params.py - change it there, re-run, done.

Coordinate system (mm):  X forward, Y left, Z up.
    z = 0    wheel axle and centre of the lower deck
    z = -21  floor
    z = H    underside of the upper deck (H solved from the CG target)
"""
from __future__ import annotations

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

import numpy as np
import trimesh
from shapely.geometry import Polygon, box
from shapely.ops import unary_union

import params as P

ENGINE = "manifold"
STL_DIR = os.path.join(HERE, "stl")
PNG_DIR = os.path.join(HERE, "preview")
os.makedirs(STL_DIR, exist_ok=True)
os.makedirs(PNG_DIR, exist_ok=True)

# ---------------------------------------------------------------- primitives
def boxm(sx, sy, sz, cx=0.0, cy=0.0, cz=0.0):
    m = trimesh.creation.box(extents=(sx, sy, sz))
    m.apply_translation((cx, cy, cz))
    return m


def cyl(r, z0, z1, cx=0.0, cy=0.0, sections=32):
    m = trimesh.creation.cylinder(radius=r, height=z1 - z0, sections=sections)
    m.apply_translation((cx, cy, (z0 + z1) * 0.5))
    return m


def rrect(w, h, r, seg=10):
    b = box(-w / 2.0, -h / 2.0, w / 2.0, h / 2.0)
    if r <= 0:
        return b
    return b.buffer(-r, quad_segs=seg).buffer(r, quad_segs=seg)


def extrude(poly, z0, z1):
    """Extrude a shapely Polygon or MultiPolygon between two z planes."""
    if poly is None or poly.is_empty:
        return None
    geoms = list(poly.geoms) if hasattr(poly, "geoms") else [poly]
    out = []
    for g in geoms:
        if g.area <= 0.5:
            continue
        m = trimesh.creation.extrude_polygon(g, height=z1 - z0)
        m.apply_translation((0.0, 0.0, z0))
        out.append(m)
    return trimesh.util.concatenate(out) if out else None


def uni(*ms):
    ms = [m for m in ms if m is not None]
    if not ms:
        return None
    if len(ms) == 1:
        return ms[0]
    return trimesh.boolean.union(ms, engine=ENGINE)


def cut(a, *bs):
    if a is None:
        return None
    bs = [b for b in bs if b is not None]
    if not bs:
        return a
    return trimesh.boolean.difference([a] + bs, engine=ENGINE)


def wedge(pts_xz, y0, y1):
    """Triangular prism: XZ cross-section swept along Y (chamfer cutter)."""
    verts = [(x, y0, z) for x, z in pts_xz] + [(x, y1, z) for x, z in pts_xz]
    return trimesh.convex.convex_hull(np.array(verts))


# ---------------------------------------------------------------- honeycomb
def hexes(region, r):
    minx, miny, maxx, maxy = region.bounds
    dx, dy = 1.5 * r, math.sqrt(3.0) * r
    ang = np.radians(np.arange(0.0, 360.0, 60.0))
    cells = []
    i0, i1 = int(minx / dx) - 2, int(maxx / dx) + 2
    j0, j1 = int(miny / dy) - 2, int(maxy / dy) + 2
    for i in range(i0, i1 + 1):
        for j in range(j0, j1 + 1):
            cx, cy = i * dx, j * dy + (dy * 0.5 if i % 2 else 0.0)
            p = Polygon([(cx + r * math.cos(a), cy + r * math.sin(a)) for a in ang])
            if p.intersects(region):
                cells.append(p)
    if not cells:
        return Polygon()
    holes = unary_union(cells).intersection(region)
    holes = holes.buffer(-P.HEX_WALL / 2.0, join_style=2, quad_segs=2)
    geoms = list(holes.geoms) if hasattr(holes, "geoms") else [holes]
    return unary_union([g for g in geoms if g.area >= 8.0])


def field(outer, keepouts):
    """Open honeycomb field: outer outline, less solid keep-outs (+3 mm margin)."""
    keep = unary_union(keepouts).buffer(1.5, join_style=2)
    return outer.difference(keep)


# ---------------------------------------------------------------- lower deck
POST_C = P.DECK_X / 2.0 - P.POST_INSET - P.POST / 2.0   # 40.0
WIN_X, WIN_Y = 15.0, 25.0      # IMU access window in the plate
BAR_X, BAR_Y = 13.0, 30.0      # dropped IMU cross-bar
SKIRT_OUT, SKIRT_IN = 49.0, 46.0
SKIRT_TOP, SKIRT_BOT = 8.0, -2.0


def build_lower_base():
    plate = extrude(rrect(P.DECK_X, P.DECK_Y, P.CORNER_R), P.DECK_Z0,
                    P.DECK_Z0 + P.PLATE_T)

    k_tabs = [box(sx * 26, sy * 35, sx * 35, sy * 43)
              for sx in (-1, 1) for sy in (-1, 1)]
    k_imu = box(-16, -26, 16, 26)
    k_posts = [box(cx - 7, cy - 7, cx + 7, cy + 7)
               for cx in (-POST_C, POST_C) for cy in (-POST_C, POST_C)]
    region = field(rrect(P.DECK_X, P.DECK_Y, P.CORNER_R).buffer(-P.RAIL_W),
                   k_tabs + [k_imu] + k_posts)
    plate = cut(plate, extrude(hexes(region, P.HEX_R),
                               P.DECK_Z0 - 0.5, P.DECK_Z0 + P.PLATE_T + 0.5))

    # motor bays: open under the gearbox, four screw tabs carry the clamps
    for sy in (-1, 1):
        plate = cut(plate, boxm(68, 23, 12, 0, sy * (P.MOTOR_Y + 0.5), 6))
    for sx in (-1, 1):
        for sy in (-1, 1):
            plate = uni(plate, boxm(9.2, 8.2, 4.1, sx * 30.5, sy * P.MOTOR_Y, 5.95))

    # IMU access window through the plate
    plate = cut(plate, boxm(2 * WIN_X, 2 * WIN_Y, 12, 0, 0, 6))

    # dropped IMU cross-bar, full thickness, at the axle
    bar = boxm(2 * BAR_X, 2 * BAR_Y, 4.4, 0, 0, 2.2)
    bar = cut(bar, cyl(1.7, -1, 6, 0, 8), cyl(1.7, -1, 6, 0, -8))
    lower = uni(plate, bar)

    # 10 mm bumper skirt, 1 mm inboard of the deck edge so it clears the wheels
    ring = extrude(rrect(2 * SKIRT_OUT, 2 * SKIRT_OUT, 6), SKIRT_BOT,
                   P.DECK_Z0 + P.PLATE_T)
    ring = cut(ring, extrude(rrect(2 * SKIRT_IN, 2 * SKIRT_IN, 3),
                             SKIRT_BOT - 1, SKIRT_TOP + 1))
    lower = uni(lower, ring)
    # wheel arches: the wheels own the +/-Y sides, so the skirt stops short
    lower = cut(lower,
                boxm(68, 16, 7.8, 0, P.MOTOR_Y + 8.0, 0.05),
                boxm(68, 16, 7.8, 0, -P.MOTOR_Y - 8.0, 0.05))

    # 45 deg chamfer on the four straight bottom edges (1.5 x 1.5 mm)
    c, xo = 1.5, SKIRT_OUT
    for s in (1, -1):
        lower = cut(lower, wedge([(s * (xo - c), SKIRT_BOT),
                                  (s * xo, SKIRT_BOT + c),
                                  (s * (xo + 0.5), SKIRT_BOT)], -46, 46))
        pts = [(s * (xo - c), SKIRT_BOT), (s * xo, SKIRT_BOT + c),
               (s * (xo + 0.5), SKIRT_BOT)]
        v = [(x, y, z) for x in (-46, 46) for y, z in pts]
        lower = cut(lower, trimesh.convex.convex_hull(np.array(v)))
    return lower


def build_upper(H):
    plate = extrude(rrect(P.DECK_X, P.DECK_Y, P.CORNER_R), H, H + P.UPPER_T)
    k_pcb = box(-P.PCB_ZONE_X / 2 - 1, -P.PCB_ZONE_Y / 2 - 1,
                P.PCB_ZONE_X / 2 + 1, P.PCB_ZONE_Y / 2 + 1)
    k_posts = [box(cx - 7, cy - 7, cx + 7, cy + 7)
               for cx in (-POST_C, POST_C) for cy in (-POST_C, POST_C)]
    k_clip = [box(cx - 4.5, cy - 4.5, cx + 4.5, cy + 4.5)
              for cx in (-CLIP_LEG_X, CLIP_LEG_X) for cy in (-CLIP_LEG_Y, CLIP_LEG_Y)]
    region = field(rrect(P.DECK_X, P.DECK_Y, P.CORNER_R).buffer(-P.RAIL_W),
                   [k_pcb] + k_posts + k_clip)
    plate = cut(plate, extrude(hexes(region, P.HEX_R_UPPER),
                               H - 0.5, H + P.UPPER_T + 0.5))
    # two rounded lightening slots in the free side bands
    for sy in (-1, 1):
        slot = box(-26, sy * 37 - 4, 26, sy * 37 + 4)
        slot = slot.buffer(4.0, quad_segs=6).buffer(-4.0, quad_segs=6)
        plate = cut(plate, extrude(slot, H - 0.5, H + P.UPPER_T + 0.5))

    # 4 x M3 at +/-30 / +/-20 (breadboard / custom PCB), 4 x post clearance,
    # 4 x clip pilot
    holes = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            holes.append(cyl(1.7, H - 1, H + 5, sx * P.PCB_HOLE_X, sy * P.PCB_HOLE_Y))
            holes.append(cyl(1.7, H - 1, H + 5, sx * POST_C, sy * POST_C))
            holes.append(cyl(1.7, H - 1, H + 5, sx * CLIP_LEG_X, sy * CLIP_LEG_Y))
    return cut(plate, *holes)


CLIP_LEG_X, CLIP_LEG_Y = 46.0, 16.5
CLIP_LEG, CLIP_H = 6.0, 18.0


# ---------------------------------------------------------------- TT clamp
CLAMP_X = 33.0          # outer half-length
CLAMP_WALL = 4.9        # material each side of the pocket
POCKET_X = P.MOTOR_L / 2 + P.CLAMP_CLEAR          # 28.1
POCKET_Y = P.MOTOR_W / 2 + P.CLAMP_CLEAR          # 11.6


def build_clamp():
    """U-cradle: motor slides in from the side, cradle bolts up into the deck."""
    m = boxm(2 * POCKET_X, 2 * POCKET_Y, 3.0, 0, 0, -15.5)      # bottom 3 mm
    for s in (-1, 1):
        m = uni(m, boxm(CLAMP_X - POCKET_X, 2 * POCKET_Y, 21.0,
                        s * (CLAMP_X + POCKET_X) / 2, 0, -6.5))
    m = cut(m, boxm(2 * POCKET_X, 2 * POCKET_Y + 2, 18.5, 0, 0, -4.75))
    for s in (-1, 1):
        m = cut(m, cyl(1.25, -1, 5, s * (CLAMP_X + POCKET_X) / 2, 0))
    return m


# ---------------------------------------------------------------- battery clip
def build_clip(H):
    z0 = H + P.UPPER_T
    m = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            m = uni(m, boxm(CLIP_LEG, CLIP_LEG, CLIP_H,
                            sx * CLIP_LEG_X, sy * CLIP_LEG_Y,
                            z0 + CLIP_H / 2))
    # frame at the battery-bottom plane (18 mm up): the pack rests on it
    for sy in (-1, 1):
        m = uni(m, boxm(2 * CLIP_LEG_X + CLIP_LEG, 6, 4,
                        0, sy * CLIP_LEG_Y, z0 + CLIP_H - 2))
    for sx in (-1, 1):
        m = uni(m, boxm(6, 2 * CLIP_LEG_Y, 4,
                        sx * 31.0, 0, z0 + CLIP_H - 2))
    # locating lip, 0.5 mm clear of the pack, 3 mm tall
    for sy in (-1, 1):
        m = uni(m, boxm(61, 2, 3, 0, sy * 17.5, z0 + CLIP_H + 1.5))
    for sx in (-1, 1):
        m = uni(m, boxm(2, 33, 3, sx * 30.5, 0, z0 + CLIP_H + 1.5))
    for sx in (-1, 1):
        for sy in (-1, 1):
            m = cut(m, cyl(1.25, z0 - 1, z0 + 3,
                           sx * CLIP_LEG_X, sy * CLIP_LEG_Y))
    return m


# ---------------------------------------------------------------- posts
def post_mass(H):
    h = H - (P.DECK_Z0 + P.PLATE_T)
    v = 4.0 * (P.POST * P.POST * h - math.pi * (P.POST_HOLE / 2) ** 2 * 12.0)
    return v / 1000.0 * P.PLA_DENSITY_G_CM3 * P.PRINT_EFFECTIVE_FRACTION


def build_posts(H):
    z0 = P.DECK_Z0 + P.PLATE_T - 0.2
    m = None
    for sx in (-1, 1):
        for sy in (-1, 1):
            p = boxm(P.POST, P.POST, H - z0, sx * POST_C, sy * POST_C,
                     (H + z0) / 2)
            p = cut(p, cyl(P.POST_HOLE / 2, H - 12.5, H + 1,
                           sx * POST_C, sy * POST_C))
            m = uni(m, p)
    return m

# ---------------------------------------------------------------- mass model
DENS = P.PLA_DENSITY_G_CM3 * P.PRINT_EFFECTIVE_FRACTION
ELEC_MASS = (P.ESP32_MASS + P.DRV8833_MASS + P.LM2596_MASS + P.WIRING_MASS
             + P.BREADBOARD_MASS + 4 * 0.5)
HW_MASS = P.HARDWARE_MASS + 4 * 0.4
H_REF = 60.0


def measure():
    b = {
        "lower": build_lower_base(),
        "upper": build_upper(H_REF),
        "clamp": build_clamp(),
        "clip": build_clip(H_REF),
    }
    m = {k: v.volume / 1000.0 * DENS for k, v in b.items()}
    cz = {k: float(v.centroid[2]) for k, v in b.items()}
    cz["clip"] -= H_REF + P.UPPER_T          # clip centroid, upper-deck local
    return b, m, cz


def mass_items(H, m, cz):
    top = P.DECK_Z0 + P.PLATE_T
    return [
        ("TT motor + 42 mm wheel, x2", 2 * (P.MOTOR_MASS + P.WHEEL_MASS), 0.0),
        ("motor clamp, x2", 2 * m["clamp"], cz["clamp"]),
        ("lower deck + bumper", m["lower"], cz["lower"]),
        ("GY-521 IMU", P.IMU_MASS, 6.0),
        ("upper deck", m["upper"], H + P.UPPER_T / 2),
        ("corner posts, x4", post_mass(H), (top + H) / 2),
        ("battery clip", m["clip"], H + P.UPPER_T + cz["clip"]),
        ("LiPo 500 mAh 2S", P.BATT_MASS,
         H + P.UPPER_T + P.BATT_LIFT + P.BATT_H / 2),
        ("ESP32 + DRV8833 + LM2596 + wiring + breadboard", ELEC_MASS,
         H + P.UPPER_T + 7.0),
        ("M3 hardware", HW_MASS, 0.5 * (6.0 + H + P.UPPER_T)),
    ]


def solve_H(m, cz):
    lo, hi = 10.0, 160.0
    for _ in range(80):
        mid = 0.5 * (lo + hi)
        it = mass_items(mid, m, cz)
        z = sum(q * h for _, q, h in it) / sum(q for _, q, _ in it)
        if z < P.CG_TARGET_Z:
            lo = mid
        else:
            hi = mid
    return 0.5 * (lo + hi)


# ---------------------------------------------------------------- export
def export_print(name, mesh, z_to_zero=True):
    m = mesh.copy()
    lo = m.bounds[0][2]
    if z_to_zero:
        m.apply_translation((0, 0, -lo))
    m.export(os.path.join(STL_DIR, name))
    return m


def export_flipped(name, mesh):
    """Print the lower deck deck-top-down: no supports, plate flat on the bed."""
    m = mesh.copy()
    m.apply_scale((1.0, 1.0, -1.0))
    trimesh.repair.fix_normals(m)
    m.apply_translation((0, 0, -m.bounds[0][2]))
    m.export(os.path.join(STL_DIR, name))
    return m


def build_standoffs_print(H):
    L = H - (P.DECK_Z0 + P.PLATE_T)
    m = None
    for i in range(2):
        for j in range(2):
            x, y = i * 14.0, j * 14.0
            p = boxm(P.POST, P.POST, L, x, y, L / 2)
            p = cut(p, cyl(P.POST_HOLE / 2, L - 12.0, L + 1, x, y))
            m = uni(m, p)
    return m


def build_pcb_standoff():
    m = None
    for i in range(2):
        for j in range(2):
            x, y = i * 10.0, j * 10.0
            s = cyl(3.0, 0.0, 5.0, x, y, sections=24)
            s = cut(s, cyl(1.7, -1, 6, x, y))
            m = uni(m, s)
    return m
# ---------------------------------------------------------------- preview
def render(parts, path, elev, azim):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    fig = plt.figure(figsize=(8, 8), dpi=150)
    ax = fig.add_subplot(111, projection="3d")
    light = np.array([0.35, -0.55, 0.75])
    light = light / np.linalg.norm(light)
    all_tri, all_col = [], []
    for mesh, color, alpha in parts:
        tri = mesh.vertices[mesh.faces]
        n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        ln = np.linalg.norm(n, axis=1, keepdims=True)
        ln[ln == 0] = 1.0
        n = n / ln
        sh = 0.45 + 0.55 * np.clip(n @ light, 0, 1)
        rgb = np.clip(np.asarray(color)[None, :] * sh[:, None], 0, 1)
        all_tri.append(tri)
        all_col.append(np.concatenate(
            [rgb, np.full((len(rgb), 1), alpha)], axis=1))
    # one collection: matplotlib then depth-sorts every triangle, not every part
    ax.add_collection3d(Poly3DCollection(
        np.concatenate(all_tri), facecolors=np.concatenate(all_col),
        edgecolors="none"))
    pts = np.vstack([p[0].vertices for p in parts])
    lo, hi = pts.min(0), pts.max(0)
    c = (lo + hi) * 0.5
    r = (hi - lo).max() * 0.52
    ax.set_xlim(c[0] - r, c[0] + r)
    ax.set_ylim(c[1] - r, c[1] + r)
    ax.set_zlim(c[2] - r, c[2] + r)
    ax.set_box_aspect((1, 1, 1))
    ax.view_init(elev=elev, azim=azim)
    ax.set_axis_off()
    fig.tight_layout(pad=0.1)
    fig.savefig(path)
    plt.close(fig)
    print("  preview ->", os.path.basename(path))


def wheel(y):
    m = trimesh.creation.cylinder(radius=P.WHEEL_R, height=P.WHEEL_W, sections=48)
    m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    m.apply_translation((0, y, 0))
    return m


def assemble(H, lower, upper, clamp, clip):
    ps = []
    ps.append((lower, (0.22, 0.52, 0.82), 1.0))
    ps.append((build_posts(H), (0.45, 0.45, 0.50), 1.0))
    ps.append((upper, (0.35, 0.68, 0.95), 1.0))
    for s in (-1, 1):
        c = clamp.copy()
        c.apply_translation((0, s * P.MOTOR_Y, 0))
        ps.append((c, (0.92, 0.55, 0.18), 1.0))
        g = boxm(P.MOTOR_L, P.MOTOR_W, 18, 0, s * P.MOTOR_Y, -5)
        ps.append((g, (0.55, 0.55, 0.58), 0.55))
        ps.append((wheel(s * P.WHEEL_Y), (0.12, 0.12, 0.14), 0.35))
    ps.append((clip, (0.85, 0.75, 0.30), 1.0))
    ps.append((boxm(P.BATT_L, P.BATT_W, P.BATT_H, 0, P.BATT_Y,
                    H + P.UPPER_T + P.BATT_LIFT + P.BATT_H / 2),
               (0.85, 0.30, 0.32), 0.45))
    ps.append((boxm(PCB_ZONE_X if False else P.PCB_ZONE_X - 1.5,
                    P.PCB_ZONE_Y - 1.5, 8.5, 0, 0,
                    H + P.UPPER_T + 4.25), (0.93, 0.93, 0.88), 0.5))
    return ps


# ---------------------------------------------------------------- notes
def write_notes(H, items, m, cz):
    total = sum(q for _, q, _ in items)
    cgz = sum(q * h for _, q, h in items) / total
    L = cgz + P.WHEEL_R
    f = math.sqrt(9.81 / (L / 1000.0)) / (2 * math.pi)
    bump = math.degrees(math.atan2(SKIRT_BOT + P.WHEEL_R, SKIRT_OUT))
    deck_edge = math.degrees(math.atan2(P.DECK_Z0 + P.PLATE_T + P.WHEEL_R,
                                        P.DECK_X / 2.0))
    top = P.DECK_Z0 + P.PLATE_T
    rows = "\n".join(
        "| {} | {:.1f} | {:.1f} |".format(n, q, h) for n, q, h in items)

    txt = f"""# Chassis - design notes

Generated by `cad/generate.py` (params in `cad/params.py`). Units mm / g.
Axle is z = 0, floor is z = -{P.WHEEL_R:.0f}. +X is forward.

## Result

| | |
|---|---|
| lower deck plate | {P.DECK_X:.0f} x {P.DECK_Y:.0f} x {P.PLATE_T:.0f} mm, honeycomb skeleton |
| upper deck underside | **{H:.1f} mm above the axle** (top {H + P.UPPER_T:.1f}) |
| battery bottom | {H + P.UPPER_T + P.BATT_LIFT:.1f} mm above the axle |
| overall height | {H + P.UPPER_T + P.BATT_LIFT + P.BATT_H + 3:.0f} mm |
| CG height | **{cgz:.1f} mm above the axle = {cgz + P.WHEEL_R:.1f} mm above the floor** |
| total mass | **{total:.0f} g** |
| printed mass | {m['lower'] + m['upper'] + 2 * m['clamp'] + m['clip'] + post_mass(H):.0f} g |
| pendulum | L = {L:.1f} mm -> {f:.2f} Hz, {2 * math.pi * f:.1f} rad/s |

The target was {P.TARGET_CG_ABOVE_FLOOR:.0f} mm above the floor
({P.CG_TARGET_Z:.0f} mm above the axle). The generator solves the upper deck
height for it; change a mass in `params.py` and it re-solves.

X-CG and Y-CG are **0.0 mm** by construction: every mass sits on the
centreline. In a real build the wiring bundle and the battery strap are the
only asymmetry - 1 mm of battery offset moves the Y-CG by
{P.BATT_MASS / total:.2f} mm, so a 3 mm strap error is < 0.5 mm of CG shift.
That is below the 1-2 mm the IMU's zero point drifts anyway.

## Mass budget

| item | mass (g) | z (mm) |
|---|---|---|
{rows}
| **total** | **{total:.1f}** | **{cgz:.1f}** |

Printed mass uses solid volume x {P.PLA_DENSITY_G_CM3} g/cm3 x
{P.PRINT_EFFECTIVE_FRACTION} (3 walls + 25 % gyroid), so the real print will
land within about 10 %.

## Why this geometry balances

* The battery is the heaviest single item and sits highest, on 4 legs, 18 mm
  over the deck. That is what pushes the CG to {P.TARGET_CG_ABOVE_FLOOR:.0f} mm
  without stacking the electronics up there.
* The IMU sits on a dropped cross-bar at the axle (z = {4.4/2:.1f} mm, x = 0).
  Any accelerometer offset from the rotation axis shows up as a false
  acceleration term; 2 mm is negligible, 40 mm is not.
* Motors and clamps are the lowest mass, so they act as ballast.
* Lower CG would be more stable but faster (2.63 Hz at 36 mm); 57 mm from the
  floor gives 2.09 Hz, which is the "slower inverted pendulum" you asked for.

## Bumper and tipping

The skirt hangs 10 mm under the deck, 1 mm inboard of the deck edge (it would
otherwise rub the wheels), with a 1.5 x 1.5 mm chamfer on the bottom edge.

* skirt touches the floor at **{bump:.1f} deg** of tilt
* the bare deck edge would touch at **{deck_edge:.1f} deg**

So the bumper always takes the hit first and the deck never scrapes. A true
28 deg contact is not possible on a 100 mm deck centred on the axle - the deck
corner itself hits at {deck_edge:.1f} deg. The solution here is better for the
electronics: the skirt hits at {bump:.1f} deg and, being chamfered, slides.

## Print settings

PLA, 0.4 mm nozzle, 0.2 mm layers, 3 perimeters, 25 % gyroid, no supports.

| file | qty | orientation |
|---|---|---|
| `lower_deck.stl` | 1 | exported deck-top-down; plate flat on the bed, skirt and IMU bar grow up |
| `upper_deck.stl` | 1 | flat, either face |
| `motor_clamp_x2.stl` | 2 | bottom plate on the bed, cradle opens upward |
| `battery_clip.stl` | 1 | legs on the bed, frame and lips grow up |
| `standoffs_x4.stl` | 4 | upright |
| `pcb_standoff_x4.stl` | 4 | upright |

If your slicer complains about the flipped lower deck, just rotate it 180 deg
about X - the export is already mirrored so the deck top is on the bed.

## Hardware

| item | qty | use |
|---|---|---|
| M3 x 12 self-tapping | 8 | 4 upper deck -> posts, 4 clip legs |
| M3 x 10 self-tapping | 4 | 2 per motor clamp, from below into the lower deck |
| M3 x 8 | 4 | PCB / breadboard standoffs |
| M3 x 6 + nut | 2 | IMU to the cross-bar |
| 20 mm Velcro strap | 1 | battery retention (the clip is a cradle, not a latch) |

## Assembly

1. Slide each TT gearbox into a clamp from the side (open ends), shaft facing
   out. Bolt the clamp to the underside of the lower deck, 2 x M3 x 10.
2. Bolt the IMU to the dropped cross-bar, 2 x M3 x 6 from below, board on top.
   Check the hole pitch first - most GY-521 boards have no mounting holes, so
   drill 2 x 3.2 mm at {2 * 8} mm spacing or use the double-sided pad.
3. Screw the 4 posts to the upper deck (M3 x 12 from above into the post tops).
   The post holes are 12 mm deep; use heat-set inserts if you re-open them often.
4. Bolt the battery clip to the upper deck, 4 x M3 x 12 from below.
5. Mount the breadboard or PCB on the 4 standoffs at +/-{P.PCB_HOLE_X:.0f} /
   +/-{P.PCB_HOLE_Y:.0f}. The zone is {P.PCB_ZONE_X:.0f} x {P.PCB_ZONE_Y:.0f} mm,
   which takes a half-size 400-point breadboard (83.5 x 54.7).
6. Battery into the cradle, strap it, then balance/calibrate.

## Electronics stack height

The pack sits 18 mm over the upper deck, as specified. That clears a custom
PCB (a few mm of parts) easily. A half-size breadboard (8.5 mm) **plus** a
DevKitC (~11 mm with the USB) is about 19.5 mm, so it just touches the pack.
Two fixes, both one line:

* mount the ESP32 on the lower deck's side rail instead of the breadboard, or
* raise `BATT_LIFT` to 26 in `params.py` and re-run. The generator re-solves H
  so the CG stays at 57 mm; the upper deck simply drops a few mm.

## Check with calipers before printing

Search was unavailable, so these are standard values - verify the four that
matter and edit `params.py`:

| value | used | why it matters |
|---|---|---|
| gearbox L x W x H | {P.MOTOR_L:.0f} x {P.MOTOR_W:.0f} x {P.MOTOR_H:.0f} | clamp pocket |
| shaft height above gearbox bottom | 14 | clamp height / ground clearance |
| wheel dia x width | {P.WHEEL_D:.0f} x {P.WHEEL_W:.0f} | skirt arch, track |
| battery L x W x H | {P.BATT_L:.0f} x {P.BATT_W:.0f} x {P.BATT_H:.0f} | clip frame, CG |
| GY-521 hole pitch | 16 | IMU bar holes |

Ground clearance under the clamp is {P.WHEEL_R - 17:.0f} mm (clamp bottom at
z = -17, floor at z = -{P.WHEEL_R:.0f}). If your gearbox is taller than
{P.MOTOR_H:.0f} mm, print the clamp bottom 2 mm thick instead of 3 mm, or
raise the axle in the z-stack (`MOTOR_TOP_Z` / clamp offsets) and re-run.

## Firmware coupling

The CG height changes the plant gain: the torque needed to hold a lean grows
with L. It is also the number in the pendulum frequency above. With L =
{L:.0f} mm the angle loop needs roughly

    Kp ~ 3..6        (PWM per degree)
    Kd ~ 0.02..0.05  (PWM per deg/s)

Start at the firmware defaults, then trim. Do not raise Kp to make it "snappy":
with no encoders the loop has nothing to catch a runaway except Kd.
"""
    with open(os.path.join(HERE, "design_notes.md"), "w", encoding="utf-8") as fh:
        fh.write(txt)
    print("  notes -> design_notes.md")
# ---------------------------------------------------------------- main
def main():
    print("measuring parts ...")
    b, m, cz = measure()
    H = solve_H(m, cz)
    items = mass_items(H, m, cz)
    total = sum(q for _, q, _ in items)
    cgz = sum(q * h for _, q, h in items) / total
    print("  H = {:.1f} mm, CG = {:.1f} mm above axle ({:.1f} above floor), "
          "{:.0f} g".format(H, cgz, cgz + P.WHEEL_R, total))

    lower = b["lower"]
    upper = build_upper(H)
    clamp = b["clamp"]
    clip = build_clip(H)

    print("exporting ...")
    export_flipped("lower_deck.stl", lower)
    export_print("upper_deck.stl", upper)
    export_print("motor_clamp_x2.stl", clamp)
    export_print("battery_clip.stl", clip)
    export_print("standoffs_x4.stl", build_standoffs_print(H))
    export_print("pcb_standoff_x4.stl", build_pcb_standoff())

    print("checking meshes ...")
    for name, mesh in [("lower", lower), ("upper", upper), ("clamp", clamp),
                       ("clip", clip), ("posts", build_posts(H))]:
        ok = mesh.is_watertight and mesh.volume > 100.0
        print("  {:9s} watertight={} volume={:7.2f} cm3 tris={:5d}".format(
            name, ok, mesh.volume / 1000.0, len(mesh.faces)))
        if not ok:
            raise SystemExit("bad mesh: " + name)

    print("previews ...")
    parts = assemble(H, lower, upper, clamp, clip)
    floor = boxm(150, 150, 1, 0, 0, -P.WHEEL_R - 0.5)
    cgdot = trimesh.creation.icosphere(radius=2.0, subdivisions=2)
    cgdot.apply_translation((0, 0, cgz))
    render(parts + [(floor, (0.80, 0.80, 0.80), 0.55),
                    (cgdot, (0.95, 0.10, 0.10), 1.0)],
           os.path.join(PNG_DIR, "iso.png"), 22, -55)
    render([(lower, (0.22, 0.52, 0.82), 1.0)],
           os.path.join(PNG_DIR, "lower.png"), 30, -50)
    render(parts, os.path.join(PNG_DIR, "top.png"), 89, -90)
    render(parts + [(floor, (0.80, 0.80, 0.80), 0.55),
                    (cgdot, (0.95, 0.10, 0.10), 1.0)],
           os.path.join(PNG_DIR, "side.png"), 0, -90)

    write_notes(H, items, m, cz)
    print("done.")


if __name__ == "__main__":
    main()