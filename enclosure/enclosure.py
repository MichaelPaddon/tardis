#!/usr/bin/env python3
"""
Parametric enclosure for Olimex ESP32-PoE-ISO + Adafruit Ultimate GPS v3.

Target process : JLCPCB MJF, HP PA12-HP (black-dyed)
Fixings        : brass heat-set inserts (M2 / M2.5 boards, M3 lid posts)

Coordinate frame (interior):
    origin = inner SW corner of the cavity, at floor-top level
    +X -> East,  +Y -> North,  +Z -> Up
    South wall  = -Y side  (Olimex RJ45 protrudes here)
    North wall  = +Y side  (SMA antenna bulkhead here)

All board-hole coordinates below were extracted from the supplied CAD files:
    ESP32-PoE-ISO_Rev_M.kicad_pcb  -> 3x O2.2 NPTH mounting holes
    Adafruit Ultimate GPS.brd      -> 2x O2.5 plated mounting holes
"""
import cadquery as cq
from cadquery import Vector, Solid

# --------------------------------------------------------------------------
# 1. GLOBAL PARAMETERS  (edit these)
# --------------------------------------------------------------------------
WALL   = 2.0      # side wall thickness
FLOOR  = 2.0      # base floor thickness
LID    = 2.5      # lid plate thickness

STANDOFF_H = 12.0 # board standoff height (under-board airflow gap)
IH         = 30.0 # interior height: floor-top -> lid underside (clears RJ45 ~27)

# --- board edge clearances (interior) ---
SIDE_GAP   = 10.0 # board long edge -> side wall  (room for corner supports)
BOARD_GAP  = 10.0 # gap between the two boards
ESP_SOUTH  = 1.0  # Olimex south PCB edge -> inner south wall (RJ45 proud)
ESP_NORTH  = 10.0 # Olimex north PCB edge -> inner north wall
GPS_SOUTH  = 10.0 # GPS  south(hole) PCB edge -> inner south wall

# --- board outlines (extracted) ---
ESP_W, ESP_L = 28.0, 98.15
GPS_W, GPS_L = 25.4, 34.29
PCB_T        = 1.6

# --- heat-set insert / boss table  (od, insert melt-bore, insert depth, bolt clr) ---
M2   = dict(od=6.0, ins_d=3.2, ins_h=4.0, bolt=2.4)
M2_5 = dict(od=7.0, ins_d=3.6, ins_h=5.0, bolt=2.9)
M3   = dict(od=8.0, ins_d=4.0, ins_h=6.0, bolt=3.4)

# --- RJ45 cutout (south wall) ---
# The jack sits ON the PCB top, which the standoffs lift to STANDOFF_H + PCB_T,
# so the opening must be derived from that height (not hard-coded).
RJ45_BODY_W = 16.0   # F.Fab body width, extracted from the KiCad footprint
RJ45_BODY_H = 13.5   # jack height above PCB  (LPJ4112CNL datasheet - VERIFY)
RJ45_CLR    = 1.0    # clearance around the jack in the opening
RJ45_W  = RJ45_BODY_W + 2*RJ45_CLR
RJ45_Z0 = STANDOFF_H + PCB_T - RJ45_CLR
RJ45_Z1 = STANDOFF_H + PCB_T + RJ45_BODY_H + RJ45_CLR

# --- SMA bulkhead bore (north wall) ---
SMA_D    = 6.5    # 6.35 nominal + clearance
SMA_FLAT = 0.6    # anti-rotation flat depth into the bore
SMA_Z    = IH/2

# --- vents ---
VENT_W, VENT_PITCH = 3.0, 6.0
VENT_Z0, VENT_Z1   = 6.0, 24.0

# --------------------------------------------------------------------------
# 2. DERIVED GEOMETRY
# --------------------------------------------------------------------------
IW = SIDE_GAP + ESP_W + BOARD_GAP + GPS_W + SIDE_GAP          # interior width
IL = ESP_SOUTH + ESP_L + ESP_NORTH                            # interior length
OW, OL = IW + 2*WALL, IL + 2*WALL                             # outer footprint

# board placement: Olimex West, GPS East
ESP_X0 = SIDE_GAP                       # Olimex west edge
GPS_X0 = SIDE_GAP + ESP_W + BOARD_GAP   # GPS west edge

def esp(bx, by):   # board-local (RJ45 end = high board-Y) -> case interior
    return (ESP_X0 + bx, ESP_SOUTH + (ESP_L - by))
def gps(bx, by):   # GPS hole-edge (board-Y=34.29) faces south
    return (GPS_X0 + bx, GPS_SOUTH + (GPS_L - by))

# mounting holes (board-local) extracted from the source files
ESP_HOLES = [esp(7.64, 95.42), esp(2.56, 27.48), esp(25.42, 27.48)]   # A, B, C
GPS_HOLES = [gps(2.54, 31.75), gps(22.86, 31.75)]                     # 1, 2
RJ45_CX, RJ45_CY = esp(19.05, 95.293)                                # jack centre X

# board PCB rectangles (interior coords) — used by check_clearances()
ESP_RECT = (ESP_X0, ESP_X0 + ESP_W, ESP_SOUTH, ESP_SOUTH + ESP_L)
GPS_RECT = (GPS_X0, GPS_X0 + GPS_W, GPS_SOUTH, GPS_SOUTH + GPS_L)

# lid corner posts — tucked hard into the corners (embed ~0.3 mm into the
# walls) so the Olimex west edge clears them with tolerance margin. The
# limiting gap is verified by check_clearances() at build time.
POST_INSET = 3.7
POSTS = [(POST_INSET, POST_INSET), (POST_INSET, IL - POST_INSET),
         (IW - POST_INSET, IL - POST_INSET), (IW - POST_INSET, POST_INSET)]

# --------------------------------------------------------------------------
# 3. PRIMITIVE HELPERS
# --------------------------------------------------------------------------
def box(x0, y0, z0, dx, dy, dz):
    return cq.Workplane(obj=Solid.makeBox(dx, dy, dz, Vector(x0, y0, z0)))

def cyl(cx, cy, z0, d, h):
    return cq.Workplane(obj=Solid.makeCylinder(d/2.0, h, Vector(cx, cy, z0)))

def cone(cx, cy, z0, r1, r2, h):
    return cq.Workplane(obj=Solid.makeCone(r1, r2, h, Vector(cx, cy, z0)))

def hollow_post(cx, cy, h, spec):
    """Solid pier (union) + bore tool (cut). Insert melts in top; bolt clears
    through to floor -> bolt-length tolerant + powder escape."""
    pier = cyl(cx, cy, 0, spec["od"], h)
    bore = (cyl(cx, cy, h - spec["ins_h"], spec["ins_d"], spec["ins_h"] + 0.1)
            .union(cyl(cx, cy, -FLOOR - 0.1, spec["bolt"], h + FLOOR + 0.2)))
    return pier, bore

# --------------------------------------------------------------------------
# 4. BASE
# --------------------------------------------------------------------------
def build_base():
    base = box(-WALL, -WALL, -FLOOR, OW, OL, FLOOR + IH)          # outer block
    base = base.cut(box(0, 0, 0, IW, IL, IH + 2))                # hollow cavity

    bores = []
    # board standoffs
    for (cx, cy) in ESP_HOLES:
        p, b = hollow_post(cx, cy, STANDOFF_H, M2);   base = base.union(p); bores.append(b)
    for (cx, cy) in GPS_HOLES:
        p, b = hollow_post(cx, cy, STANDOFF_H, M2_5); base = base.union(p); bores.append(b)
    # lid corner posts (full height)
    for (cx, cy) in POSTS:
        p, b = hollow_post(cx, cy, IH, M3);           base = base.union(p); bores.append(b)
    for b in bores:
        base = base.cut(b)

    # --- RJ45 cutout (south wall) --- kept inside the wall (+0.3 into cavity)
    base = base.cut(box(RJ45_CX - RJ45_W/2, -WALL - 1, RJ45_Z0,
                        RJ45_W, WALL + 1.3, RJ45_Z1 - RJ45_Z0))

    # --- SMA bore + anti-rotation flat (north wall) ---
    sma_x = (GPS_HOLES[0][0] + GPS_HOLES[1][0]) / 2.0   # centred over GPS
    sma = cq.Workplane(obj=Solid.makeCylinder(
        SMA_D/2, WALL + 2, Vector(sma_x, IL - 1, SMA_Z), Vector(0, 1, 0)))
    base = base.cut(sma)
    base = base.union(box(sma_x - 1.5, IL - WALL - 0.1,
                          SMA_Z + SMA_D/2 - SMA_FLAT, 3.0, WALL + 0.2, SMA_FLAT))

    # --- wall vents (south flanking RJ45, north flanking SMA) ---
    def vslot(x0):
        return box(x0, -WALL - 1, VENT_Z0, VENT_W, OL + 2, VENT_Z1 - VENT_Z0)
    south_keep = (RJ45_CX - RJ45_W/2 - 2, RJ45_CX + RJ45_W/2 + 2)
    north_keep = (sma_x - 6, sma_x + 6)
    vent_keepout = POST_INSET + M3["od"]/2 + 2.0   # stay clear of corner posts
    x = vent_keepout
    while x < IW - vent_keepout:
        in_s = south_keep[0] < x + VENT_W and x < south_keep[1]
        in_n = north_keep[0] < x + VENT_W and x < north_keep[1]
        # south wall slot
        if not in_s:
            base = base.cut(box(x, -WALL - 1, VENT_Z0, VENT_W, WALL + 2, VENT_Z1 - VENT_Z0))
        # north wall slot  (start at IL-1 so it cuts clean through to IL+WALL+1)
        if not in_n:
            base = base.cut(box(x, IL - 1, VENT_Z0, VENT_W, WALL + 2, VENT_Z1 - VENT_Z0))
        x += VENT_PITCH
    return base

# --------------------------------------------------------------------------
# 5. LID
# --------------------------------------------------------------------------
def build_lid():
    lid = box(-WALL, -WALL, IH, OW, OL, LID)
    top = IH + LID
    # countersunk M3 bolt holes over the corner posts
    for (cx, cy) in POSTS:
        lid = lid.cut(cyl(cx, cy, IH - 0.1, M3["bolt"], LID + 0.2))
        lid = lid.cut(cone(cx, cy, top - 1.4, 1.7, 3.1, 1.4 + 0.01))
    # lid vents: two columns leaving a central spine over the board gap
    for (x0, x1) in [(8, ESP_X0 + ESP_W), (GPS_X0, 76)]:
        y = 16.0
        while y < IL - 14:
            lid = lid.cut(box(x0, y, IH - 0.1, x1 - x0, VENT_W, LID + 0.2))
            y += VENT_PITCH
    return lid

# --------------------------------------------------------------------------
# 6. CLEARANCE CHECK  (boards vs corner columns)
# --------------------------------------------------------------------------
def check_clearances(tol=0.6):
    """Min edge-to-edge gap between each PCB outline and each corner post.
    `tol` is the worst-case MJF tolerance stack (post pos + standoff pos)."""
    import math
    R = M3["od"] / 2.0
    rows, worst = [], 1e9
    for bn, (x0, x1, y0, y1) in [("Olimex", ESP_RECT), ("GPS", GPS_RECT)]:
        for i, (cx, cy) in enumerate(POSTS):
            px, py = min(max(cx, x0), x1), min(max(cy, y0), y1)
            gap = math.hypot(cx - px, cy - py) - R
            worst = min(worst, gap)
            if gap < 6.0:
                rows.append((bn, i, gap))
    print("\nBoard <-> corner-post clearance (nearest posts):")
    for bn, i, gap in sorted(rows, key=lambda r: r[2]):
        print(f"  {bn:7s} post#{i} @ {str(POSTS[i]):>18s}  gap = {gap:5.2f} mm")
    wc = worst - tol
    verdict = "PASS" if wc > 0 else "*** FAIL ***"
    print(f"  min nominal gap = {worst:.2f} mm | worst-case (-{tol}) = "
          f"{wc:.2f} mm -> {verdict}")
    return worst


# --------------------------------------------------------------------------
# 7. EXPORT
# --------------------------------------------------------------------------
if __name__ == "__main__":
    from cadquery import exporters
    check_clearances()
    base, lid = build_base(), build_lid()
    for name, obj in [("base", base), ("lid", lid)]:
        exporters.export(obj, f"{name}.step")
        exporters.export(obj, f"{name}.stl")
        bb = obj.val().BoundingBox()
        print(f"{name:5s}  X {bb.xmin:7.2f}..{bb.xmax:7.2f}  "
              f"Y {bb.ymin:7.2f}..{bb.ymax:7.2f}  Z {bb.zmin:6.2f}..{bb.zmax:6.2f}")
    print(f"\nInterior  {IW:.1f} x {IL:.1f} x {IH:.1f} mm")
    print(f"Exterior  {OW:.1f} x {OL:.1f} x {FLOOR+IH+LID:.1f} mm (excl. RJ45)")
    print("ESP holes:", [f"({x:.1f},{y:.1f})" for x, y in ESP_HOLES])
    print("GPS holes:", [f"({x:.1f},{y:.1f})" for x, y in GPS_HOLES])
