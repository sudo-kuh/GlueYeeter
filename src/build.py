"""
Squeeze-bottle glue gun v2 - modelled on the reference photos.
Gun frame: x = toward nozzle (0 = rear face of housing), z = up (0 = bottle axis), y = sideways.
Two clamshell halves (y>0 = side A "label side", y<0 = side B "screw side"), trigger, stand, adapter.
"""
import math, os
import numpy as np
import manifold3d as m3
from manifold3d import Manifold as M, CrossSection as CS, JoinType, OpType

m3.set_circular_segments(80)
HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "..", "stl"); os.makedirs(OUT, exist_ok=True)

# ---------------- parameters ----------------
BOTTLE_D  = 40.0
BORE_R    = BOTTLE_D / 2 + 1.0       # 42 mm bore
HW        = 25.0                     # half width -> body 50 mm wide
WALL      = 3.5                      # shell side wall
FILLET    = 7.0                      # outer edge rounding (45-deg start, printable)
HOUSING_X = 73.0                     # sleeve length (bottle sticks out behind)
TOP_Z     = 30.0
FLOOR_Z   = -25.0                    # underside of bore floor
CHIN_FRONT = 90.0                    # inner face of front stop (bottle cylinder ends here)
NECK_R    = 12.5                     # notch in the front stop for the shoulder/neck
PIVOT     = (57.0, -37.0)
TRIG_T    = 18.0
SLOT      = (9.0, 61.0)              # window in the bore floor for the pressure plate
BUMP      = (30.0, -29.5, 4.5)       # rounded tip of the trigger arm (x, z, r) that lifts the plate
PAD_L, PAD_T = 36.0, 6.0            # pressure plate length / thickness
PAD_TOP_REST = -22.0                # plate top at rest (bottle bottom is ~-21)
SLOT_HW   = TRIG_T / 2 + 0.5
SCREW_SEAT_Y = -6.0                  # screw head seat depth on side B (M3x20 screws)
PILOT_D   = 2.7                      # M3 screw bite in side A (or drill 4.0 for heat-set inserts)
SCREWS    = [(14.0, 25.5), (58.0, 25.5),     # housing top
             (26.5, -43.5),                   # trigger stop rib
             (84.0, -29.5),                   # chin
             (15.0, -73.0), (10.5, -96.0)]    # grip
GRIP_HOLES = [(-56, 5.0), (-67, 5.5), (-79, 6.0), (-90, 6.5), (-101, 7.0)]
SMALL_BOTTLE_D = 30.0
POSE_BETA = 72.0                     # stand: nose-down angle from horizontal
NOZZLE_LEN = 48.0                    # how far the nozzle sticks out past the front stop
WELL_SPARE = 8.0                     # room under the nozzle tip for a sponge / plug


# ---------------- helpers ----------------
def cs(pts):
    return CS([[(float(a), float(b)) for a, b in pts]], m3.FillRule.NonZero)

def rnd(c, convex=2.0, concave=2.0):
    if concave: c = c.offset(concave, JoinType.Round).offset(-concave, JoinType.Round)
    if convex:  c = c.offset(-convex, JoinType.Round).offset(convex, JoinType.Round)
    return c

def ext_xz(c, y0, y1):
    return M.extrude(c, y1 - y0).translate((0, 0, -y1)).rotate((90, 0, 0))

def cyl_y(x, z, r, y0, y1, seg=0):
    c = CS.circle(r, seg) if seg else CS.circle(r)
    return ext_xz(c.translate((x, z)), y0, y1)

def cyl_x(r, x0, x1, r2=None):
    return M.cylinder(x1 - x0, r, r if r2 is None else r2).rotate((0, 90, 0)).translate((x0, 0, 0))

def box(x0, x1, y0, y1, z0, z1):
    return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))

def union(parts): return M.batch_boolean(parts, OpType.Add)

def filleted_half(outline, y_out, r=FILLET, step=0.5):
    """Extrude outline from y=0 to y_out (>0) with a printable round on the outer (bed) edge."""
    t0 = r * (1 - 1 / math.sqrt(2))
    def inset(t):
        if t >= r: return 0.0
        if t >= t0: return r - math.sqrt(r * r - (r - t) ** 2)
        return (r - math.sqrt(r * r - (r - t0) ** 2)) + (t0 - t)
    parts = [ext_xz(outline, 0, y_out - r + 0.01)]
    n = int(math.ceil(r / step))
    for i in range(n):
        ta, tb = i * step, min(r, (i + 1) * step)
        parts.append(ext_xz(outline.offset(-inset(ta), JoinType.Round), y_out - tb, y_out - ta))
    return union(parts)


# ---------------- body outline (side view) ----------------
def housing_cs():
    return cs([(0, FLOOR_Z), (HOUSING_X, FLOOR_Z), (HOUSING_X - 4, TOP_Z), (0, TOP_Z)])

def chin_cs():
    return cs([(HOUSING_X - 6, -37), (CHIN_FRONT + 3.5, -35.5), (CHIN_FRONT + 3.5, -12), (HOUSING_X - 6, -12)])

GRIP_REAR  = [(18, -30), (16.5, -42), (11, -60), (7, -78), (4.5, -96), (2.0, -106.5), (3, -111.5), (8, -113.5)]
GRIP_FRONT = [(30, -110.5), (31.5, -104), (29.5, -96), (31, -84), (36, -70), (44, -56), (51, -48)]

def lower_cs():
    pts = [(8, -20)] + GRIP_REAR + GRIP_FRONT + \
          [(58, -45.5), (66, -45), (75, -40.5), (82, -37.5), (CHIN_FRONT + 3.5, -35.5), (CHIN_FRONT + 3.5, -20)]
    return cs(pts)

def outline():
    return rnd(housing_cs() + chin_cs() + lower_cs(), 2.5, 6.0)

def openings_cs():
    """Inner region of the shells that is open: grip channel (front) and trigger exit (bottom)."""
    rear_inner = [(x + 4.5, z) for (x, z) in GRIP_REAR[1:6]]
    pts = [(24, -34)] + rear_inner + [(7.5, -108.5), (200, -108.5), (200, -38.5), (44, -38.5)]
    return cs(pts)


# ---------------- trigger (rest pose) ----------------
def trigger_cs():
    arm   = cs([(27, -38), (57, -38), (57, -30), (27, -30)])
    slope = CS.circle(BUMP[2]).translate((BUMP[0], BUMP[1]))       # rounded tip under the plate
    hub   = CS.circle(7.0).translate(PIVOT)
    # slim tapered lever, finger face (rear) gently curved
    zs = np.linspace(-38, -104, 14)
    rear, front = [], []
    for z in zs:
        t = (z + 38) / -66
        xr = 59.5 + 21.0 * t - 2.2 * math.sin(math.pi * t)       # concave finger face
        w = 10.5 + 2.0 * math.sin(math.pi * min(1, t * 1.4)) - 1.0 * t
        rear.append((xr, z)); front.append((xr + w, z))
    lever = cs([(50, -33)] + rear + front[::-1] + [(66, -33)])
    t = rnd(arm + slope + hub + lever, 1.5, 2.0)
    return t - CS.circle(4.5 / 2).translate(PIVOT)

def chamfer_slab(c, half_t, ch=1.6, steps=4):
    parts = [ext_xz(c, -(half_t - ch), half_t - ch)]
    for i in range(steps):
        d = ch * (steps - i) / steps                      # inset at this layer
        y_in, y_out = half_t - ch + ch * i / steps, half_t - ch + ch * (i + 1) / steps
        ci = c.offset(-d + ch / steps / 2, JoinType.Round)
        parts += [ext_xz(ci, y_in, y_out), ext_xz(ci, -y_out, -y_in)]
    return union(parts)

def trigger():
    return chamfer_slab(trigger_cs(), TRIG_T / 2) - cyl_y(*PIVOT, 4.5 / 2, -20, 20)

def pad():
    """Rocking pressure plate. Sits in the floor window, groove seats on the trigger's rounded tip."""
    bx, bz, br = BUMP
    z0 = PAD_TOP_REST - PAD_T
    p = rnd(cs([(bx - PAD_L / 2, z0), (bx + PAD_L / 2, z0), (bx + PAD_L / 2, PAD_TOP_REST), (bx - PAD_L / 2, PAD_TOP_REST)]), 1.5, 0)
    p -= CS.circle(br + 0.25).translate((bx, bz))
    return chamfer_slab(p, SLOT_HW - 0.35, ch=1.0, steps=3)

def pad_at(pd, deg):
    """Plate follows the tip of the arm and stays level against the bottle."""
    px, pz = PIVOT; bx, bz, _ = BUMP
    a = math.radians(deg); rx, rz = bx - px, bz - pz
    nx, nz = rx * math.cos(a) + rz * math.sin(a), -rx * math.sin(a) + rz * math.cos(a)
    return pd.translate((nx - rx, 0, nz - rz))

def trigger_at(trg, deg):          # +deg = squeezing
    px, pz = PIVOT
    return trg.translate((-px, 0, -pz)).rotate((0, deg, 0)).translate((px, 0, pz))


# ---------------- body ----------------
def side_details(y_face, sign):
    """Shallow surface details on the outer face: top band line, rail panel, blank label panel."""
    d = []
    band = cs([(4, 11.0), (68, 11.0), (68, 12.0), (4, 12.0)])
    rail_out = rnd(cs([(8, -2.5), (60, -2.5), (60, 8.5), (8, 8.5)]), 3, 0)
    rail = rail_out - rail_out.offset(-1.0, JoinType.Round)
    label = rnd(cs([(12, -23), (63, -23), (63, -4.5), (12, -4.5)]), 3, 0)
    for c, depth in [(band, 0.8), (rail, 0.8), (label, 0.7)]:
        y0, y1 = (y_face - depth, y_face + 1) if sign > 0 else (y_face - 1, y_face + depth)
        d.append(ext_xz(c, y0, y1))
    return union(d)

def half(sign):
    """sign=+1 -> side A (y in [0,HW]); sign=-1 -> side B (built mirrored)."""
    o = outline()
    h = filleted_half(o, HW)                                       # y in [0, HW]
    # hollow shell below the bore floor + open channel/trigger exit
    inner = (o.offset(-WALL, JoinType.Round) ^ cs([(-50, FLOOR_Z), (200, FLOOR_Z), (200, -200), (-50, -200)]))
    cav = inner + openings_cs()
    h -= ext_xz(cav, -1, HW - WALL)
    # bore, chin cradle, front stop notch, squeeze window
    h -= cyl_x(BORE_R, -5, CHIN_FRONT)
    h -= cyl_x(NECK_R, CHIN_FRONT - 1, CHIN_FRONT + 10)
    h -= box(CHIN_FRONT - 1, CHIN_FRONT + 10, -NECK_R, NECK_R, -1, 40)     # notch open to the top
    h -= box(SLOT[0], SLOT[1], -1, SLOT_HW, PAD_TOP_REST - PAD_T - 2.0, -15)   # window + room for the plate
    # inner bosses / ribs (added back)
    bosses = [cyl_y(*PIVOT, 7.0, TRIG_T / 2 + 0.3, HW - 1),
              ext_xz(cs([(22, -46), (31, -46), (31, -39), (22, -39)]), 0, HW - 1)]   # trigger rest stop
    for (x, z) in SCREWS[2:]:
        bosses.append(cyl_y(x, z, 4.5, 0, HW - 1))
    h += union(bosses) ^ ext_xz(o, -1, HW + 1)
    # grip holes through the side wall
    for (z, d) in GRIP_HOLES:
        xr = np.interp(-z, [-p[1] for p in GRIP_REAR], [p[0] for p in GRIP_REAR])
        xf = np.interp(-z, [-p[1] for p in GRIP_FRONT[::-1]], [p[0] for p in GRIP_FRONT[::-1]])
        h -= cyl_y((xr + xf) / 2 + 1.0, z, d / 2, HW - WALL - 2, HW + 1)
    h -= side_details(HW, +1)
    # fasteners (geometry is built for y>0 then mirrored for side B)
    for (x, z) in SCREWS:
        if sign > 0:   # side A: blind pilot holes, clean face
            h -= cyl_y(x, z, PILOT_D / 2, -1, HW - 3.0)
        else:          # side B: clearance + head counterbore
            h -= cyl_y(x, z, 3.4 / 2, -1, HW + 1)
            h -= cyl_y(x, z, 6.4 / 2, -SCREW_SEAT_Y, HW + 1)
    h -= cyl_y(*PIVOT, 4.3 / 2, -1, HW + 1)
    if sign < 0:
        h -= cyl_y(*PIVOT, 7.4 / math.sqrt(3), HW - 5.0, HW + 1, 6)       # M4 nut trap
        h = h.mirror((0, 1, 0))
    return h


# ---------------- small-bottle adapter ----------------
def adapter(length=HOUSING_X - 3):
    r_out = BORE_R - 0.3
    r_s = SMALL_BOTTLE_D / 2 + 0.75
    zc = -BORE_R + SMALL_BOTTLE_D / 2
    p = CS.circle(r_out) - CS.circle(r_s).translate((0, zc))
    p = p ^ CS.square((2 * r_out + 2, r_out - zc)).translate((-r_out - 1, zc + 2))
    p = rnd(p, 1.0, 0)
    inner = p.offset(-2.0, JoinType.Miter)
    ribs = CS.square((2.0, 60)).translate((-7, -10)) + CS.square((2.0, 60)).translate((5, -10))
    return M.extrude(p - (inner - ribs), length)


# ---------------- bottle model (for previews / stand keep-out) ----------------
def bottle(extra=0.0):
    r = BOTTLE_D / 2 + extra
    return union([cyl_x(r, -16, CHIN_FRONT), cyl_x(r, CHIN_FRONT, CHIN_FRONT + 8, 11 + extra),
                  cyl_x(11 + extra, CHIN_FRONT + 7.9, CHIN_FRONT + 22),
                  cyl_x(6 + extra, CHIN_FRONT + 21.9, CHIN_FRONT + 48, 1.0 + extra)])


# ---------------- stand ----------------
def posed(man, beta=POSE_BETA):
    return man.rotate((0, beta, 0))

def keepout(man, c=0.5):
    """Cheap clearance: union of copies shifted by +-c along the axes."""
    sh = [(c, 0, 0), (-c, 0, 0), (0, c, 0), (0, -c, 0), (0, 0, c), (0, 0, -c), (0, 0, 0)]
    return union([man.translate(s) for s in sh])

def stand(body_full, trg):
    PLATE = 5.0
    g_body = posed(body_full)
    g_trg_rest = [posed(trigger_at(trg, a)) for a in (-2, 0, 3)]
    g_bot = posed(bottle(0.8))
    zmin_trg = min(t.bounding_box()[2] for t in g_trg_rest)
    b = math.radians(POSE_BETA)
    tipx = CHIN_FRONT + NOZZLE_LEN                      # nozzle tip in gun frame
    ntip = np.array([tipx * math.cos(b), 0.0, -tipx * math.sin(b)])
    lift = max(PLATE + 3.0 - zmin_trg,                  # trigger tip hovers over the plate
               PLATE + 3.0 + WELL_SPARE - ntip[2])      # nozzle tip clears the well floor
    tr = lambda m: m.translate((0, 0, lift))
    g_body, g_bot = tr(g_body), tr(g_bot); g_trg_rest = [tr(t) for t in g_trg_rest]
    gun_ko = keepout(g_body, 0.4) + g_bot
    trg_ko = union([keepout(t, 1.0) for t in g_trg_rest])
    b = math.radians(POSE_BETA)
    # cup centred under the front of the housing
    front = g_body.trim_by_plane((0, 0, -1), -(g_body.bounding_box()[2] + 25))
    fb = front.bounding_box()
    cup_x = (fb[0] + fb[3]) / 2 + 3
    cup_r = 26.0
    cup_h = fb[2] + 13.0                                # seat 13 mm deep around the front of the gun
    ntx = ntip[0]
    cup = M.batch_hull([M.cylinder(1.0, cup_r).translate((ntx, 0, 0)),
                        M.cylinder(1.0, cup_r).translate((cup_x, 0, cup_h - 1.0))])
    # nozzle well along the bottle axis, floor 3 mm above the plate
    well = tr(posed(cyl_x(12.5, CHIN_FRONT - 2, CHIN_FRONT + 90)))
    well = well ^ box(-500, 500, -500, 500, PLATE + 3.0, 500)
    # side pocket for a spare plug / sponge (the blue part in the photo)
    tb = union(g_trg_rest).bounding_box()
    away = 1.0 if cup_x > tb[0] else -1.0
    plug = M.cylinder(40, 8.0).translate((ntx + away * (cup_r - 9.5), 0, PLATE + 3.0))
    cup = cup - gun_ko - well - plug
    # two fins either side of the trigger tip (trigger rests between them, carries no load)
    tip = [t.trim_by_plane((0, 0, -1), -(tb[2] + 14)).bounding_box() for t in g_trg_rest][1]
    tx = (tip[0] + tip[3]) / 2
    fins = []
    for y0 in (-(TRIG_T / 2 + 1.5 + 4.0), TRIG_T / 2 + 1.5):
        f = rnd(cs([(tx - 9, 0), (tx + 9, 0), (tx + 6, tip[2] + 16), (tx - 6, tip[2] + 16)]), 2.0, 0)
        fins.append(ext_xz(f, y0, y0 + 4.0))
    fins = union(fins) - trg_ko - gun_ko
    # oval plate with the big cut-out between fins and cup
    x0, x1 = min(tx, cup_x, ntx) - 22, max(tx, cup_x, ntx) + cup_r + 6
    plate = rnd(cs([(x0, -42), (x1, -42), (x1, 42), (x0, 42)]), 32, 0)
    cl = min(cup_x, ntx)
    hx0, hx1 = (tx + 14, ntx - cup_r - 3) if cup_x > tx else (max(cup_x, ntx) + cup_r + 3, tx - 14)
    if hx1 - hx0 > 20:
        plate -= rnd(cs([(hx0, -24), (hx1, -24), (hx1, 24), (hx0, 24)]), 18, 0)
    pl = M.extrude(plate, PLATE) - trg_ko
    return union([pl, cup, fins]), lift


def save(man, name):
    import trimesh
    mm = man.to_mesh()
    tm = trimesh.Trimesh(np.array(mm.vert_properties)[:, :3], np.array(mm.tri_verts), process=False)
    tm.export(os.path.join(OUT, name))
    return tm

def to_bed(man):
    return man.translate((0, 0, -man.bounding_box()[2]))

if __name__ == "__main__":
    A, B = half(+1), half(-1)
    T = trigger()
    st, lift = stand(A + B, T)
    files = [(to_bed(A.rotate((-90, 0, 0))), "body_side_A.stl"),
             (to_bed(B.rotate((90, 0, 0))), "body_side_B_screws.stl"),
             (to_bed(T.rotate((90, 0, 0))), "trigger.stl"),
             (to_bed(pad().rotate((90, 0, 0))), "pressure_plate.stl"),
             (adapter(), "adapter_30mm_bottle.stl"),
             (st, "stand.stl")]
    for man, n in files:
        tm = save(man, n)
        print(f"{n:28s} watertight={tm.is_watertight} vol={tm.volume/1000:6.1f}cm3 size={np.round(tm.extents,1)}")
