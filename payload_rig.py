# CASTOR payload rig v0.2: laser-cut slot-together wheel + printed latches (latch.py). FreeCAD 1.0 generator.
#   freecadcmd payload_rig.py     geometry, clash check, mass report, physics.yaml, meshes/, STEP, print/*.stl, laser/*.dxf
#   freecad payload_rig.py        the same plus colours and .FCStd; RIG_SHOTS=1 also writes screenshots
# Units mm. z = 0 is the underside of the bottom deck. x points at rib 0. Ribs every 45 deg.
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
sys.path.insert(0, HERE)
import importlib
import FreeCAD as App
import Part, MeshPart
from FreeCAD import Vector as V
import latch as K
importlib.reload(K)
from latch import box, cyl, prism, round_prism

OUT = os.environ.get("RIG_OUT", HERE)
P = dict(
    latch_points=(0, 3, 5),    # ribs that carry a latch (3-drone demo: 0, 135, 225 deg); every rib has the holes
    anchor_r=300.0,            # cable bar radius
    anchor_z=44.0,             # cable bar height
    tilt=25.0,                 # cable latch mouth leans outwards, deg
    t=3.0,                     # sheet thickness: MEASURE the sheet you buy and set it here
    slot_fit=0.1,              # extra width of slots
    deck_r=125.0, rib_h=51.0,
    rib_r0=66.0, rib_r1=314.0,
    rim_r0=288.0, rim_r1=312.0,
    payload_bar_z=7.0, payload_dir=22.5,     # payload latch: bar height, direction of its long side
    seat_r=75.0, seat_ang=(7.5, 127.5, 247.5),
    dome_r=7.0, squash=0.8,    # TPU dome radius and how much the latch squeezes the domes
    ply=0.60e-3,               # g/mm3, assumed: weigh a sheet
)
if os.environ.get("RIG_LATCHES"):          # e.g. RIG_LATCHES=0,2,4,6 for a 4-drone setup (castor-main setups/)
    P["latch_points"] = tuple(int(x) for x in os.environ["RIG_LATCHES"].split(","))
T = P["t"]; H = P["rib_h"]
ZR0, ZR1 = T, T + H                    # ribs
ANG = [45.0 * i for i in range(8)]
S = os.environ.get("SOL", "jf0530")              # the solenoid sold in Sri Lanka (tronic.lk); SOL=mini for the ZHO-0420S

def rotz(s, deg):
    s = s.copy(); s.rotate(V(0, 0, 0), V(0, 0, 1), deg); return s
def polar(r, deg):
    return r * math.cos(math.radians(deg)), r * math.sin(math.radians(deg))
def ring(r0, r1, z0, z1):
    return cyl(r1, z0, z1).cut(cyl(r0, z0 - 1, z1 + 1))
def sector(r0, r1, a0, a1, z0, z1, corner=4.0):
    s = Part.makeCylinder(r1, z1 - z0, V(0, 0, z0), V(0, 0, 1), a1 - a0).cut(cyl(r0, z0 - 1, z1 + 1))
    s = rotz(s, a0)
    try: s = s.makeFillet(corner, [e for e in s.Edges if len(e.Vertexes) == 2 and abs(e.Vertexes[0].Z - e.Vertexes[1].Z) > 0.5 and isinstance(e.Curve, Part.Line)])
    except Exception: pass
    return s

PARTS = []      # name, shape, colour, group, mass in g or density in g/mm3
def add(name, shape, colour, group, mat):
    PARTS.append((name, shape, colour, group, mat)); return shape
C = dict(ply=(0.85, 0.71, 0.50), ply2=(0.78, 0.62, 0.40), abs=(0.16, 0.17, 0.20), fork=(0.95, 0.45, 0.10), pawl=(0.80, 0.10, 0.12),
         steel=(0.62, 0.63, 0.66), sol=(0.15, 0.30, 0.65), tpu=(0.10, 0.60, 0.55), pcb=(0.05, 0.45, 0.15), black=(0.05, 0.05, 0.05),
         batt=(0.20, 0.55, 0.85), cable=(0.95, 0.85, 0.10), payload=(0.95, 0.70, 0.35), lid=(0.75, 0.88, 0.95), purple=(0.45, 0.20, 0.60),
         al=(0.75, 0.75, 0.78), red=(0.85, 0.1, 0.1))
ABS = 1.05e-3 * 0.9; TPU = 1.2e-3 * 0.4

# ------------------------------------------------------------------ placing a latch
def put_cable(s, ang):
    """latch frame -> rib frame: x outwards, y up, then lean outwards by tilt; back plate against the rib face"""
    s = s.copy(); t = P["tilt"]
    s.translate(V(-K.A, 0, 0))
    s.rotate(V(0, 0, 0), V(0, 0, 1), -t)
    s.rotate(V(0, 0, 0), V(1, 0, 0), 90)                       # x->X, y->Z, z->-Y
    s.translate(V(P["anchor_r"], -T / 2, P["anchor_z"]))
    return rotz(s, ang)

def put_payload(s):
    """mouth down, bar on the rig axis"""
    s = s.copy()
    s.translate(V(-K.A, 0, -K.ZT / 2))
    s.rotate(V(0, 0, 0), V(1, 0, 0), -90)                      # x->X, y->-Z, z->+Y
    s.translate(V(0, 0, P["payload_bar_z"]))
    return rotz(s, P["payload_dir"])

def mount_holes(r=1.6, t=40):
    """the latch's three M3 holes, in the latch frame"""
    return Part.makeCompound([cyl(r, -t, t, x, y) for x, y in K.MOUNT])

# ------------------------------------------------------------------ sheet parts
def tslot(x, z_edge, up):
    """slot for an M3 x 12 bolt and nut entering a vertical sheet (drawn in the x-z plane) from an edge"""
    d = 1 if up else -1
    def b(x0, x1, a, c):
        lo, hi = sorted((z_edge + d * a, z_edge + d * c)); return Part.makeBox(x1 - x0, 40, hi - lo, V(x0, -20, lo))
    return [b(x - 1.65, x + 1.65, -1, 10.5), b(x - 2.9, x + 2.9, 4.4, 7.1)]

TAB_HUB, BOLT_HUB = (88.0, 100.0), 112.0
TAB_RIM, BOLT_RIM = (291.0, 299.0), 306.0

def vsheet(pts):
    """vertical sheet in the x-z plane, centred on y = 0"""
    w = [V(x, -T / 2, z) for x, z in pts]
    return Part.Face(Part.makePolygon(w + [w[0]])).extrude(V(0, T, 0))

def rib():
    r0, r1 = P["rib_r0"], P["rib_r1"]
    s = vsheet([(r0, ZR0 + 4), (86.0, ZR0 + 4), (86.0, ZR0), (r1, ZR0), (r1, 26.0), (309.0, 31.5), (262.0, 49.0), (128.0, ZR1), (r0, ZR1)])
    s = s.fuse([vsheet([(TAB_HUB[0], -0.0), (TAB_HUB[1], -0.0), (TAB_HUB[1], ZR1 + T), (TAB_HUB[0], ZR1 + T)]),
                vsheet([(TAB_RIM[0], 0), (TAB_RIM[1], 0), (TAB_RIM[1], 10), (TAB_RIM[0], 10)])])
    cut = tslot(BOLT_HUB, ZR0, True) + tslot(BOLT_HUB, ZR1, False) + tslot(BOLT_RIM, ZR0, True)
    cut.append(put_cable(mount_holes(), 0))
    # solid, no lightening windows (Kiran 2026-12-07: a rib must survive being dropped; the windows saved only 32 g)
    cut.append(put_cable(wire_hole(), 0))                     # the solenoid's leads come through here from the latch
    s = s.cut(cut).removeSplitter()
    w = put_cable(wire_hole(), 0).BoundBox.Center
    mid = lambda r: (ZR0 + rib_top(r)) / 2                      # half way up the rib
    pts = [(r, mid(r)) for r in [w.x - LACE["pitch"] * (i + 1) for i in range(20)] if r > 105]
    return s.cut(lace_holes(s, put_cable(latch_shadow(), 0), pts))

def rib_top(r):
    """height of the rib's top edge at radius r"""
    pts = [(P["rib_r0"], ZR1), (128.0, ZR1), (262.0, 49.0), (309.0, 31.5), (P["rib_r1"], 26.0)]
    for (a, za), (b, zb) in zip(pts, pts[1:]):
        if a <= r <= b: return za + (zb - za) * (r - a) / (b - a)
    return ZR1

def wire_hole(r=3.0, t=40):
    """hole through the sheet behind a latch, under the latch's wire slot, in the latch frame"""
    x, y = K.wire_point(S); return cyl(r, -t, t, x, y)

def latch_shadow():
    """everything of a latch that covers the sheet it is bolted to (no lace hole may sit under it)"""
    return K.body(S).fuse(K.lid(S)).fuse(cyl(0.1, -0.01, 0.01, 0, 0))

LACE = dict(d=5.0, pitch=48.0, margin=2.5)
def lace_holes(sheet, shadow, pts):
    """5 mm holes at the points (x, z) for lacing the leads in and out of the sheet like a shoelace; a hole is kept only
    where it has margin of solid sheet all round and the latch does not cover it"""
    out = []
    for x, z in pts:
        r = LACE["d"] / 2
        probe = Part.makeCylinder(r + LACE["margin"], 4 * T, V(x, -2 * T, z), V(0, 1, 0))
        if probe.common(sheet).Volume < 0.999 * math.pi * (r + LACE["margin"]) ** 2 * T: continue
        if probe.common(shadow).Volume > 1e-3: continue
        out.append(Part.makeCylinder(r, 4 * T, V(x, -2 * T, z), V(0, 1, 0)))
    return out

def round_v(pts, r=2.5):
    w = [V(x, -20, z) for x, z in pts]
    s = Part.Face(Part.makePolygon(w + [w[0]])).extrude(V(0, 40, 0))
    e = [e for e in s.Edges if abs(e.Vertexes[0].Y - e.Vertexes[-1].Y) > 1]
    try: return s.makeFillet(r, e)
    except Exception: return s

def rect_slot(r0, r1, ang, z0, z1, extra=0.0):
    f = P["slot_fit"]
    return rotz(box(r0 - f, r1 + f, -T / 2 - f / 2 - extra, T / 2 + f / 2 + extra, z0, z1), ang)

def bulkhead_x():
    return (-112.0, 100.0)

def bulkhead_pos(s):
    """x-z sheet -> its place behind the payload latch"""
    s = s.copy(); s.translate(V(0, -K.ZT / 2 - T / 2, 0)); return rotz(s, P["payload_dir"])

BK_TABS, BK_BOLTS = ((-81.0, -69.0), (72.0, 84.0)), (-95.0, 62.0)     # the bolt clear of the JF-0530B latch
def bulkhead():
    x0, x1 = -104.0, 92.0
    s = vsheet([(x0, ZR0), (-30, ZR0), (-24, 14.5), (9.0, 14.5), (14, ZR0), (x1, ZR0), (x1, ZR1), (x0, ZR1)])
    s = s.fuse([vsheet([(a, 0), (b, 0), (b, ZR1 + T), (a, ZR1 + T)]) for a, b in BK_TABS])
    cut = [c for x in BK_BOLTS for c in tslot(x, ZR0, True) + tslot(x, ZR1, False)]
    def on_bulkhead(sh):
        sh = sh.copy(); sh.translate(V(-K.A, 0, 0)); sh.rotate(V(0, 0, 0), V(1, 0, 0), -90); sh.translate(V(0, 0, P["payload_bar_z"])); return sh
    holes = on_bulkhead(mount_holes())
    cut += [holes, on_bulkhead(wire_hole()), round_v([(30, 13), (52, 13), (52, 44), (30, 44)]), round_v([(-66, 10), (-42, 10), (-42, 24), (-66, 24)])]
    # notches over the payload seats' screw heads on the bottom deck, where they come under the bulkhead's lower edge
    for g in P["seat_ang"]:
        for dx, dy in SEAT_BOLTS:
            x, y = rot2(P["seat_r"] + dx, dy, g - P["payload_dir"]); y += K.ZT / 2 + T / 2
            if abs(y) < T / 2 + 3.3: cut.append(cyl(3.3, ZR0 - 1, ZR0 + 2.3, x, y))
    s = s.cut(cut).removeSplitter()
    w = on_bulkhead(wire_hole()).BoundBox.Center
    pts = [(w.x, w.z + LACE["pitch"] * (i + 1)) for i in range(3)]    # straight up towards the top deck
    return s.cut(lace_holes(s, on_bulkhead(latch_shadow()), pts))

def deck_common(z0):
    z1 = z0 + T
    s = cyl(P["deck_r"], z0, z1); a, b = z0 - 1, z1 + 1
    cut = [rect_slot(*TAB_HUB, g, a, b) for g in ANG] + [cyl(1.6, a, b, *polar(BOLT_HUB, g)) for g in ANG]
    for x0, x1 in BK_TABS:
        cut.append(rotz(box(x0 - 0.1, x1 + 0.1, -K.ZT / 2 - T - 0.05, -K.ZT / 2 + 0.05, a, b), P["payload_dir"]))
    for x in BK_BOLTS:
        cut.append(rotz(cyl(1.6, a, b, x, -K.ZT / 2 - T / 2), P["payload_dir"]))
    return s, cut, a, b

def bottom_deck():
    s, cut, a, b = deck_common(0.0)
    cut += [rotz(round_prism([(-49, -K.ZT / 2 - 0.25), (19.5, -K.ZT / 2 - 0.25), (19.5, max(10.5, K.ZT / 2 + 1.5)), (-49, max(10.5, K.ZT / 2 + 1.5))], 2, a, b), P["payload_dir"]),     # latch mouth
            rotz(round_prism([(-9, -14.5), (9, -14.5), (9, 14.5), (-9, 14.5)], 2, a, b), P["payload_dir"])]          # striker cheeks
    for g in P["seat_ang"]:
        cut += [cyl(1.6, a, b, *rot2(P["seat_r"] + dx, dy, g)) for dx, dy in SEAT_BOLTS]
    for g in (67.5, 157.5, 292.5, 337.5):                                                                      # lightening
        cut.append(sector(52, 80, g - 9, g + 9, a, b))
    return s.cut(cut).removeSplitter()

def rot2(x, y, deg):
    c, n = math.cos(math.radians(deg)), math.sin(math.radians(deg)); return x * c - y * n, x * n + y * c

FC_H = 30.5 / 2            # flight controller mounting holes, M3 on a 30.5 mm square, at the rig centre (it is also the IMU)
def top_deck():
    s, cut, a, b = deck_common(ZR1)
    cut += [cyl(1.6, a, b, x, y) for x in (-FC_H, FC_H) for y in (-FC_H, FC_H)]
    cut += [box(x - 1.5, x + 1.5, -69, -53, a, b) for x in (-34, 34)]                                                  # battery strap
    cut += [cyl(1.6, a, b, x, y) for x in (-90, -62) for y in (-16, 16)]                                               # MOSFET board
    cut += [box(x - 1.2, x + 1.2, y - 3, y + 3, a, b) for x, y in ((-13, 57), (13, 57), (66, -26), (92, -26), (66, 18), (92, 18))]   # zip ties
    cut += [cyl(6, a, b, x, y) for x, y in ((40, 0), (-40, 0))]                                                        # wires
    cut += [sector(44, 80, g - 8, g + 8, a, b) for g in (45.0, 135.0, 225.0, 315.0)]                            # lighter
    return s.cut(cut).removeSplitter()

def rim_arc():
    """a quarter of the rim, ribs at 0 and 45 deg inside it (joints half way between ribs)"""
    s = rotz(Part.makeCylinder(P["rim_r1"], T, V(0, 0, 0), V(0, 0, 1), 90).cut(cyl(P["rim_r0"], -1, T + 1)), -22.5)
    cut = []
    for g in (0.0, 45.0):
        cut += [rect_slot(*TAB_RIM, g, -1, T + 1), cyl(1.6, -1, T + 1, *polar(BOLT_RIM, g))]
    for j in (-22.5, 67.5):                                    # the splice bolts at both ends
        cut += [cyl(1.6, -1, T + 1, *polar(300, g)) for g in splice_bolt_angles(j) if -22.5 < g < 67.5]
    return s.cut(cut).removeSplitter()

SPLICE_HALF = 17.0                                             # each splice reaches 17 deg either side of the joint (ribs are 22.5 deg away)
def splice_bolt_angles(joint=-22.5):
    """two M3 bolts each side of a joint, through top splice, rim and bottom splice"""
    return [joint + d for d in (-13.0, -4.0, 4.0, 13.0)]

def splice(lower=False):
    """plate over a rim joint (joint at -22.5 deg); one on top and one underneath each joint, bolted through both"""
    z0 = -T if lower else T
    s = rotz(Part.makeCylinder(P["rim_r1"] - 1, T, V(0, 0, z0), V(0, 0, 1), 2 * SPLICE_HALF).cut(cyl(P["rim_r0"] + 1, -3 * T, 3 * T)),
             -22.5 - SPLICE_HALF)
    return s.cut([cyl(1.6, -3 * T, 3 * T, *polar(300, g)) for g in splice_bolt_angles()]).removeSplitter()

# ------------------------------------------------------------------ payload interface
SEAT_BOLTS = ((-5.5, -7.0), (5.5, 7.0))
SEAT_Z = -12.0; V_Z = -4.5
DOME_Z = V_Z - P["dome_r"] * math.sqrt(2) + P["squash"]        # dome centre when latched
AD1 = DOME_Z - 1.0; AD0 = AD1 - 2 * T                          # adapter top and bottom
BAR_Z = P["payload_bar_z"] - 0.2                               # bar rests on the fork's upper prong

def seat():
    """V groove along the radius; printed standing on its flat top face"""
    s = round_prism([(-9, -11), (9, -11), (9, 11), (-9, 11)], 2, SEAT_Z, 0)
    w = V_Z - SEAT_Z
    vee = Part.Face(Part.makePolygon([V(-20, -w - 1, SEAT_Z - 1), V(-20, w + 1, SEAT_Z - 1), V(-20, 0, V_Z), V(-20, -w - 1, SEAT_Z - 1)])).extrude(V(40, 0, 0))
    s = s.cut([vee] + [cyl(1.25, -9.0 if abs(dy) < 1 else -7.5, 1, dx, dy) for dx, dy in SEAT_BOLTS])
    s.translate(V(P["seat_r"], 0, 0)); return s

def dome():
    r = P["dome_r"]
    s = Part.makeSphere(r, V(0, 0, DOME_Z)).common(cyl(r + 1, AD1, DOME_Z + r + 1)).fuse(cyl(r, AD1, DOME_Z))
    s = s.fuse([cyl(2.9, AD0 - 0.4, AD1), Part.makeCone(3.6, 2.6, 1.8, V(0, 0, AD0 - 0.2), V(0, 0, -1))])
    s.translate(V(P["seat_r"], 0, 0)); return s

def adapter(layer):
    """two glued 3 mm layers; only the upper one has the outer ring"""
    z0 = AD0 + layer * T; z1 = z0 + T
    s = cyl(34, z0, z1)
    s = s.fuse([rotz(round_prism([(0, -15), (90, -15), (90, 15), (0, 15)], 8, z0, z1), g) for g in P["seat_ang"]])
    if layer == 1: s = s.fuse(ring(76, 90, z0, z1))
    a, b = z0 - 1, z1 + 1
    cut = [cyl(3.0, a, b, *polar(P["seat_r"], g)) for g in P["seat_ang"]]
    cut += [cyl(1.6, a, b, *rot2(x, y, P["payload_dir"])) for x, y in YOKE_BOLTS]
    cut += [rotz(round_prism([(44, -2.2), (60, -2.2), (60, 2.2), (44, 2.2)], 2.1, a, b), g) for g in P["seat_ang"]]    # payload bolts M4 / straps
    if layer == 1: cut += [rotz(box(81, 85, -8, 8, a, b), g + 60) for g in P["seat_ang"]]                               # strap slots
    return s.cut(cut).removeSplitter()

YOKE_BOLTS = ((-14.5, -14.0), (14.5, -14.0), (-14.5, 14.0), (14.5, 14.0))
def yoke():
    """striker: two cheeks and a 3 x 25 mm steel pin"""
    g = K.ZT / 2 + 0.8; w = 4.4
    s = round_prism([(-19, -18.5), (19, -18.5), (19, 18.5), (-19, 18.5)], 3, AD1, AD1 + 3.0)
    for sgn in (-1, 1):
        y0, y1 = sorted((sgn * g, sgn * (g + w)))
        pts = [(-11, AD1 + 1), (11, AD1 + 1), (6.0, AD1 + 12), (5.0, BAR_Z + 2.0), (3.0, BAR_Z + 4.2), (-3.0, BAR_Z + 4.2), (-5.0, BAR_Z + 2.0), (-6.0, AD1 + 12)]
        f = Part.Face(Part.makePolygon([V(x, y0, z) for x, z in pts + pts[:1]])).extrude(V(0, y1 - y0, 0))
        s = s.fuse(f)
    s = s.removeSplitter()
    top = AD1 + 3.0                                            # round the cheeks' roots into the plate: the payload hangs from them
    root = [e for e in s.Edges if all(abs(v.Z - top) < 1e-6 for v in e.Vertexes)
            and any(f.BoundBox.ZMax > top + 0.5 for f in s.ancestorsOfType(e, Part.Face))]
    s = s.makeFillet(1.0, root)
    s = s.cut([Part.makeCylinder(K.L["press"] / 2, 2 * g + w + 3.6, V(0, -g - w - 0.2, BAR_Z), V(0, 1, 0))] + [cyl(1.6, AD1 - 1, AD1 + 9, x, y) for x, y in YOKE_BOLTS])
    return rotz(s.removeSplitter(), P["payload_dir"])
def yoke_pin():
    g = K.ZT / 2 + 0.8
    return rotz(Part.makeCylinder(1.5, 24.4, V(0, -g - 4.4, BAR_Z), V(0, 1, 0)), P["payload_dir"])

# ------------------------------------------------------------------ build
bd, td, rb, arc, sp, bk = bottom_deck(), top_deck(), rib(), rim_arc(), splice(), bulkhead()
add("Deck_bottom", bd, C["ply"], "Frame", P["ply"])
add("Deck_top", td, C["ply"], "Frame", P["ply"])
add("Bulkhead", bulkhead_pos(bk), C["ply2"], "Frame", P["ply"])
for i, g in enumerate(ANG): add(f"Rib_{i}", rotz(rb, g), C["ply2"], "Frame", P["ply"])
for i in range(4):
    add(f"Rim_{i}", rotz(arc, 90 * i), C["ply"], "Frame", P["ply"])
    add(f"Splice_top_{i}", rotz(sp, 90 * i), C["ply2"], "Frame", P["ply"])
    add(f"Splice_bottom_{i}", rotz(splice(True), 90 * i), C["ply2"], "Frame", P["ply"])
sb = []
for i in range(4):
    for g in splice_bolt_angles(-22.5 + 90 * i):
        x, y = polar(300, g)
        sb.append(Part.makeCylinder(1.5, 3 * T + 2.4, V(x, y, -T), V(0, 0, 1)).fuse([Part.makeCylinder(2.75, 1.8, V(x, y, -T - 1.8), V(0, 0, 1)),
                                                                                     Part.makeCylinder(2.75, 2.4, V(x, y, 2 * T), V(0, 0, 1))]))
add("Splice_Screws_M3x12", Part.makeCompound(sb), C["steel"], "Frame", 1.25 * len(sb))
def tbolt(x, y, z_head, up):
    d = 1 if up else -1
    return Part.makeCylinder(1.5, 12, V(x, y, z_head), V(0, 0, d)).fuse([Part.makeCylinder(2.75, 1.8, V(x, y, z_head), V(0, 0, -d)),
                                                                      Part.makeCylinder(2.75, 2.4, V(x, y, z_head + d * (T + 4.5)), V(0, 0, d))])
tb = []
for g in ANG:
    x, y = polar(BOLT_HUB, g); tb += [tbolt(x, y, 0, True), tbolt(x, y, ZR1 + T, False)]
    x, y = polar(BOLT_RIM, g); tb.append(tbolt(x, y, 0, True))
for x in BK_BOLTS:
    p = rot2(x, -K.ZT / 2 - T / 2, P["payload_dir"]); tb += [tbolt(*p, 0, True), tbolt(*p, ZR1 + T, False)]
add("T_bolts_M3x12", Part.makeCompound(tb), C["steel"], "Frame", 1.25 * len(tb))

# DETAILED_SOLENOID=1: the third-party JF-0530B model in place of the drawn box (not for committed files: not ours to publish)
_sp = K.solenoid_step(S) if os.environ.get("DETAILED_SOLENOID") else {}
SOL_STEP = Part.makeCompound(list(_sp.values())) if _sp else None
def add_latch(tag, put):
    grp = "Latch_" + tag
    add(f"Body_{tag}", put(K.body(S)), C["abs"], grp, ABS)
    add(f"Lid_{tag}", put(K.lid(S)), C["lid"], grp, P["ply"])
    m = K.moving(sol=S)
    look = dict(fork=("Fork", C["fork"], ABS), bearing=("Bearing", C["steel"], 1.6), bearing_pin=("BearingPin", C["steel"], 0.6),
                pawl=("Pawl", C["pawl"], ABS), fork_plunger=("ForkPlunger", C["fork"], ABS), fork_spring=("ForkSpring", C["steel"], 0.12),
                pawl_spring=("PawlSpring", C["steel"], 0.12))
    for k, sh in m.items():
        nm, col, mat = look[k]
        add(f"{nm}_{tag}", put(sh), col, grp, mat)
    for n, (s, mass) in K.hardware(S, T).items():
        if n == "Solenoid" and SOL_STEP: s = SOL_STEP                # the detailed model, only with DETAILED_SOLENOID=1
        add(f"{n}_{tag}", put(s), C["sol"] if n == "Solenoid" else C["steel"], grp, mass)

for i in P["latch_points"]:
    add_latch(f"cable{i}", lambda s, a=ANG[i]: put_cable(s, a))
    ring_s = K.d_ring(0.2)
    rope = Part.makeCylinder(1.0, 380, V(K.A, 10.5, K.ZT / 2), V(math.sin(math.radians(5)), math.cos(math.radians(5)), 0))
    add(f"DRing_{i}", put_cable(ring_s, ANG[i]), C["steel"], "Cables", 4.0)
    add(f"Rope_{i}", put_cable(rope, ANG[i]), C["cable"], "Cables", 1.0)
add_latch("payload", put_payload)
for i, g in enumerate(P["seat_ang"]):
    add(f"Seat_{i}", rotz(seat(), g), C["abs"], "PayloadSeats", ABS)
    add(f"Dome_{i}", rotz(dome(), g), C["tpu"], "PayloadAdapter", TPU)
add("SeatScrews", Part.makeCompound([cyl(1.5, -7, T, *rot2(P["seat_r"] + dx, dy, g)).fuse(cyl(2.75, T, T + 1.8, *rot2(P["seat_r"] + dx, dy, g)))
                                     for g in P["seat_ang"] for dx, dy in SEAT_BOLTS]), C["steel"], "PayloadSeats", 4.5)
add("Adapter_lower", adapter(0), C["ply2"], "PayloadAdapter", P["ply"])
add("Adapter_upper", adapter(1), C["ply"], "PayloadAdapter", P["ply"])
add("Striker", yoke(), C["fork"], "PayloadAdapter", ABS)
add("StrikerPin_3x25", yoke_pin(), C["steel"], "PayloadAdapter", 1.4)
add("StrikerBolts", Part.makeCompound([cyl(1.5, AD0 - 2.4, AD1 + 3, *rot2(x, y, P["payload_dir"])).fuse(
    [cyl(2.75, AD1 + 3, AD1 + 4.8, *rot2(x, y, P["payload_dir"])), cyl(3.0, AD0 - 2.4, AD0, *rot2(x, y, P["payload_dir"]))]) for x, y in YOKE_BOLTS]),
    C["steel"], "PayloadAdapter", 5.0)
add("ExamplePayload_1kg", box(-70, 70, -70, 70, AD0 - 2.6 - 100, AD0 - 2.6), C["payload"], "Payload", 1000.0)

Z0 = ZR1 + T
add("FC_standoffs", Part.makeCompound([cyl(2.5, Z0, Z0 + 5, x, y) for x in (-FC_H, FC_H) for y in (-FC_H, FC_H)]), C["al"], "Electronics", 2.0)
add("FlightController_F745_IMU", box(-18.5, 18.5, -18.5, 18.5, Z0 + 5, Z0 + 6.6).fuse([box(-8, 8, -8, 8, Z0 + 6.6, Z0 + 8), box(-18, -10, -6, 6, Z0 + 6.6, Z0 + 10)]), C["purple"], "Electronics", 10.0)
add("XIAO_ESP32S3_LoRa", box(-10.5, 10.5, 60, 78, Z0 + 1, Z0 + 9), C["pcb"], "Electronics", 8.0)
add("Antennas_WiFi_LoRa", box(-30, -26, 60, 100, Z0, Z0 + 1).fuse(cyl(2.5, Z0, Z0 + 60, 30, 76)), C["black"], "Electronics", 8.0)
add("GPS", box(66.5, 91.5, -23, 2, Z0, Z0 + 8), C["al"], "Electronics", 20.0)
add("Battery_2S_450mAh", box(-28, 28, -76, -46, Z0, Z0 + 12), C["batt"], "Electronics", 30.0)
add("MOSFET_board_4ch", box(-94, -58, -20, 20, Z0 + 3, Z0 + 4.6).fuse(box(-90, -66, -16, 16, Z0 + 4.6, Z0 + 12)), C["pcb"], "Electronics", 16.0)
add("ArmSwitch", box(69, 89, 10, 22, Z0, Z0 + 12), C["red"], "Electronics", 6.0)
WIRING = 20.0

# ------------------------------------------------------------------ clash check
def clashes(limit=0.6):
    """real overlaps between different parts; press fits, screws in plastic and springs are skipped"""
    skip = ("Bolts", "T_bolts", "Screws", "Pivots", "BearingPin", "Spring", "StrikerPin", "Rope", "Washers", "Spacers")
    items = [(n, s) for n, s, *_ in PARTS if not any(k in n for k in skip)]
    out = []
    for i in range(len(items)):
        for j in range(i + 1, len(items)):
            a, b = items[i], items[j]
            if not a[1].BoundBox.intersect(b[1].BoundBox): continue
            v = a[1].common(b[1]).Volume
            if v > limit: out.append((a[0], b[0], round(v, 1)))
    screws = [(n, s) for n, s, *_ in PARTS if "T_bolts" in n or "Screws" in n or n.startswith(("Bolts", "StrikerBolts"))]
    targets = [(n, s) for n, s, *_ in PARTS if n.startswith(("Fork", "Pawl", "Solenoid", "FlightC", "XIAO", "GPS", "Battery", "MOSFET", "Striker", "Dome", "Seat_", "Arm", "Splice", "Deck", "Rib", "Rim", "Bulkhead"))]
    for a in screws:
        for b in targets:
            if a[0] == b[0] or (a[0] == "SeatScrews" and b[0].startswith("Seat_")): continue
            if not a[1].BoundBox.intersect(b[1].BoundBox): continue
            v = sum(x.common(b[1]).Volume for x in a[1].Solids)
            if v > limit: out.append((a[0], b[0], round(v, 1)))
    return out
cl = clashes()
cl = [c for c in cl if not (c[0].startswith("Seat_") and c[1].startswith("Dome_"))]      # the domes are meant to be squeezed
print("clash check:", "no overlaps" if not cl else cl, flush=True)

# ------------------------------------------------------------------ mass report
def mass_cg(s, mat):
    if mat < 0.1: return s.Volume * mat, (s.CenterOfGravity if hasattr(s, "CenterOfGravity") else s.CenterOfMass)
    return mat, s.BoundBox.Center
rows = [(n, g, *mass_cg(s, m)) for n, s, _, g, m in PARTS] + [("Wiring", "Electronics", WIRING, V(0, 0, Z0))]
groups = {}
for n, g, m, c in rows: groups[g] = groups.get(g, 0) + m
def total(ex):
    r = [(m, c) for n, g, m, c in rows if g not in ex]; M = sum(m for m, _ in r)
    return M, sum((c * m for m, c in r), V()) * (1 / M)
lines = [f"CASTOR payload rig v0.2 - CAD mass estimate (assumed: ply {P['ply'] * 1e3:.2f} g/cm3, ABS 1.05 x 0.9 fill, TPU 1.2 x 0.4 fill, bought parts from datasheets; nothing weighed)", ""]
lines += [f"  {g:22s} {groups[g]:7.1f} g" for g in sorted(groups)]
one, frame = {}, {}
for n, g, m, c in rows:
    if g == "Frame": frame[n.split("_")[0] if n[0] != "D" else n] = frame.get(n.split("_")[0] if n[0] != "D" else n, 0) + m
    if g == "Latch_payload": one[n.split("_")[0]] = round(m, 1)
lines.append("  frame: " + ", ".join(f"{k} {v:.0f}" for k, v in frame.items()))
lines.append("  one latch: " + ", ".join(f"{k} {v}" for k, v in one.items()))
for label, ex in (("rig (no adapter, rope, payload)", ("Payload", "PayloadAdapter", "Cables")), ("rig + adapter", ("Payload", "Cables")), ("rig + adapter + 1 kg payload", ("Cables",))):
    M, cg = total(ex)
    lines.append(f"  {label:34s} {M:7.1f} g   CG z = {cg.z:6.1f} mm ({cg.z - P['anchor_z']:+6.1f} vs cable bars), xy = ({cg.x:5.1f}, {cg.y:5.1f})")
off = math.degrees(math.atan2(-(T / 2 + K.ZT / 2), P["anchor_r"]))
lines.append(f"  cable bars: radius {math.hypot(P['anchor_r'], T / 2 + K.ZT / 2):.1f} mm, height {P['anchor_z']:.0f} mm, at 45 deg steps, all {off:+.2f} deg from their rib")
report = "\n".join(lines); print(report, flush=True)
open(os.path.join(OUT, "mass_report.txt"), "w").write(report + "\n")

# ------------------------------------------------------------------ physics.yaml (castor-main setups/<name>/rig/)
# Each body's mass, centre of mass and inertia about that centre, in SI units, in the rig frame (z = 0 under the bottom
# deck, x towards rib 0), and the cable anchor of every latch rib. Density parts use FreeCAD's inertia per solid; bought
# parts given in grams are taken as uniform over their solid. Estimated, like the mass report: replace with weighed
# numbers when the rig exists.
def body_inertia(shape, mat):
    """(mass g, centre of mass mm, inertia about it g mm2 as 3x3) of one part."""
    sols = [x for x in shape.Solids if x.Volume > 1e-9]
    vol = sum(x.Volume for x in sols)
    if not sols:
        return mat if mat >= 0.1 else 0.0, shape.BoundBox.Center, [[0.0] * 3 for _ in range(3)]
    rho = mat if mat < 0.1 else mat / vol
    c = sum((x.CenterOfMass * x.Volume for x in sols), V()) * (1 / vol)
    out = [[0.0] * 3 for _ in range(3)]
    for x in sols:
        M, mi, d = x.MatrixOfInertia, rho * x.Volume, x.CenterOfMass - c
        own = ((M.A11, M.A12, M.A13), (M.A21, M.A22, M.A23), (M.A31, M.A32, M.A33))
        dv, dd = (d.x, d.y, d.z), d.x ** 2 + d.y ** 2 + d.z ** 2
        for a in range(3):
            for b in range(3):
                out[a][b] += rho * own[a][b] + mi * ((dd if a == b else 0.0) - dv[a] * dv[b])
    return rho * vol, c, out


def combine(items):
    """(mass, centre, inertia about the centre) of point-free bodies [(m, c, I)], parallel-axis theorem."""
    M = sum(m for m, _, _ in items)
    c = sum((cc * m for m, cc, _ in items), V()) * (1 / M)
    out = [[0.0] * 3 for _ in range(3)]
    for m, cc, inn in items:
        d = cc - c
        dv, dd = (d.x, d.y, d.z), d.x ** 2 + d.y ** 2 + d.z ** 2
        for a in range(3):
            for b in range(3):
                out[a][b] += inn[a][b] + m * ((dd if a == b else 0.0) - dv[a] * dv[b])
    return M, c, out


def si(m, c, inn):
    return {"mass_kg": round(m * 1e-3, 5), "center_of_mass_m": [round(v * 1e-3, 5) for v in (c.x, c.y, c.z)],
            "inertia_kg_m2": [[round(v * 1e-9, 8) for v in row] for row in inn]}


per_part = {n: (g, body_inertia(sh, m)) for n, sh, _, g, m in PARTS}
wiring = (WIRING, V(0, 0, Z0), [[0.0] * 3 for _ in range(3)])
rig_items = [b for g, b in per_part.values() if g not in ("Payload", "Cables")] + [wiring]
payload_items = [b for g, b in per_part.values() if g == "Payload"]
r_bar = math.hypot(P["anchor_r"], T / 2 + K.ZT / 2)
anchors = [[round(v * 1e-3, 5) for v in (r_bar * math.cos(math.radians(ANG[i] + off)),
                                        r_bar * math.sin(math.radians(ANG[i] + off)), P["anchor_z"])]
           for i in P["latch_points"]]
physics = {
    "source": "castor-cad/payload_rig.py",
    "estimated": True,
    "assumptions": lines[0].split("(", 1)[1].rstrip(")"),
    "solenoid": S,
    "latch_points": list(P["latch_points"]),
    "anchor_angles_deg": [round(ANG[i] + off, 3) for i in P["latch_points"]],
    "anchors_m": anchors,
    "bodies": {"rig": si(*combine(rig_items))},
}
if payload_items:
    physics["bodies"]["payload"] = si(*combine(payload_items))
    # its outline, for a simulator's collision shape: the axis-aligned box around it, rig frame
    pbb = Part.makeCompound([sh for n, sh, _, g, m in PARTS if g == "Payload"]).BoundBox
    physics["bodies"]["payload"]["box_m"] = {"min": [round(v * 1e-3, 5) for v in (pbb.XMin, pbb.YMin, pbb.ZMin)],
                                             "max": [round(v * 1e-3, 5) for v in (pbb.XMax, pbb.YMax, pbb.ZMax)]}
    physics["bodies"]["rig_with_payload"] = si(*combine(rig_items + payload_items))
with open(os.path.join(OUT, "physics.yaml"), "w") as fh:
    fh.write("# Written by castor-cad/payload_rig.py: estimated, not weighed. SI units, rig frame (z = 0 under the bottom\n"
             "# deck, x towards rib 0). Copy into castor-main setups/<name>/rig/ for the setup with these latch points.\n")
    json.dump(physics, fh, indent=2)   # JSON is YAML: no PyYAML needed in FreeCAD's Python
    fh.write("\n")
print("physics.yaml:", {k: v["mass_kg"] for k, v in physics["bodies"].items()}, "kg", flush=True)

# ------------------------------------------------------------------ meshes/ (castor-main setups/<name>/rig/meshes/)
# What the rig looks like, for the simulators: visual only, their collisions stay simple shapes. One binary STL per
# body (rig, payload) and colour, in metres in the rig frame, and meshes.yaml listing them with their colours. Coarse
# on purpose (0.5 mm chord, 0.35 rad): a picture, not a part to make. The cables are left out: the simulators draw
# their own.
MESH_DEFLECTION = (0.5, 0.35)
MESH_DEFLECTION_SMALL = (2.0, 0.8)   # the steel: screws, pins and springs, small and many; finer they are megabytes
def write_meshes():
    d = os.path.join(OUT, "meshes"); os.makedirs(d, exist_ok=True)
    to_m = App.Matrix(); to_m.scale(1e-3, 1e-3, 1e-3)
    groups = {}
    for n, sh, col, g, _ in PARTS:
        if g == "Cables": continue
        groups.setdefault(("payload" if g == "Payload" else "rig", tuple(round(c, 3) for c in col)), []).append(sh)
    items, count = [], {}
    for (body, col), shapes in sorted(groups.items()):
        count[body] = count.get(body, 0) + 1
        name = f"{body}_{count[body]}.stl"
        lin, ang = MESH_DEFLECTION_SMALL if col == tuple(round(c, 3) for c in C["steel"]) else MESH_DEFLECTION
        mesh = MeshPart.meshFromShape(Shape=Part.makeCompound(shapes), LinearDeflection=lin, AngularDeflection=ang)
        mesh.transform(to_m)
        mesh.write(os.path.join(d, name))
        items.append({"file": name, "body": body, "colour": list(col), "triangles": mesh.CountFacets})
    with open(os.path.join(d, "meshes.yaml"), "w") as fh:
        fh.write("# Written by castor-cad/payload_rig.py: what the rig looks like (visual only). Binary STL, metres, rig\n"
                 "# frame (z = 0 under the bottom deck, x towards rib 0); `body` says which body of physics.yaml it moves with.\n")
        json.dump({"source": "castor-cad/payload_rig.py", "latch_points": list(P["latch_points"]), "meshes": items}, fh,
                  indent=2)
        fh.write("\n")
    print(f"meshes/: {len(items)} STL, {sum(i['triangles'] for i in items)} triangles", flush=True)
write_meshes()

# ------------------------------------------------------------------ print/*.stl and laser/*.dxf
def stl(name, shape):
    d = os.path.join(OUT, "print"); os.makedirs(d, exist_ok=True)
    s = shape.copy(); b = s.BoundBox; s.translate(V(-b.Center.x, -b.Center.y, -b.ZMin))
    MeshPart.meshFromShape(Shape=s, LinearDeflection=0.03, AngularDeflection=0.15).write(os.path.join(d, name + ".stl"))
    print(f"  print/{name}.stl  {b.XLength:.0f} x {b.YLength:.0f} x {b.ZLength:.1f} mm", flush=True)

def flat_wires(s):
    """outline of a flat part lying in x-y: the wires of its largest bottom face"""
    f = max((f for f in s.Faces if abs(abs(f.normalAt(0, 0).z) - 1) < 1e-6), key=lambda f: f.Area)
    return f.Wires

def dxf_edges(wires, dx=0.0, dy=0.0):
    out = []
    for w in wires:
        for e in w.Edges:
            c = e.Curve
            if isinstance(c, Part.Circle):
                cx, cy = c.Center.x + dx, c.Center.y + dy
                if len(e.Vertexes) < 2: out.append(("CIRCLE", cx, cy, c.Radius)); continue
                p, m, q = e.valueAt(e.FirstParameter), e.valueAt((e.FirstParameter + e.LastParameter) / 2), e.valueAt(e.LastParameter)
                an = [math.degrees(math.atan2(v.y + dy - cy, v.x + dx - cx)) % 360 for v in (p, m, q)]
                ccw = (an[1] - an[0]) % 360 < (an[2] - an[0]) % 360
                out.append(("ARC", cx, cy, c.Radius, *((an[0], an[2]) if ccw else (an[2], an[0]))))
            elif isinstance(c, (Part.Line, Part.LineSegment)):
                a, b = e.Vertexes[0].Point, e.Vertexes[-1].Point
                out.append(("LINE", a.x + dx, a.y + dy, b.x + dx, b.y + dy))
            else:
                pts = e.discretize(24)
                out += [("LINE", a.x + dx, a.y + dy, b.x + dx, b.y + dy) for a, b in zip(pts, pts[1:])]
    return out

def write_dxf(path, ents):
    o = ["0", "SECTION", "2", "HEADER", "9", "$ACADVER", "1", "AC1009", "9", "$INSUNITS", "70", "4", "0", "ENDSEC", "0", "SECTION", "2", "ENTITIES"]
    for e in ents:
        k, v = e[0], [f"{x:.4f}" for x in e[1:]]
        o += ["0", k, "8", "CUT"]
        if k == "LINE": o += ["10", v[0], "20", v[1], "30", "0", "11", v[2], "21", v[3], "31", "0"]
        else: o += ["10", v[0], "20", v[1], "30", "0", "40", v[2]] + (["50", v[3], "51", v[4]] if k == "ARC" else [])
    open(path, "w").write("\n".join(o + ["0", "ENDSEC", "0", "EOF"]) + "\n")

def lay_xz(s):
    s = s.copy(); s.rotate(V(0, 0, 0), V(1, 0, 0), -90); return s

def stand():
    """bench stand: clamp its top edge to a table, latch hangs mouth down, weights hang from the bar"""
    s = round_prism([(-75, -20), (45, -20), (45, 95), (-75, 95)], 6, 0, T)
    h = mount_holes(); h.rotate(V(0, 0, 0), V(0, 0, 1), 180)
    return s.cut([h, round_prism([(-70, -25), (-8, -25), (-8, 8), (-70, 8)], 3, -1, T + 1)] + [cyl(2.6, -1, T + 1, x, 84) for x in (-60, -15, 30)])

def coupon():
    """fit test: 3 mm pin holes 2.8 to 3.4, M3 self-tapping holes 2.5 to 2.8, slots 3.4 (the bar's throat) and 4.5 to 4.7
    (the printed fork plunger's channel), and a pocket with the bearing's 4.4 mm bridge"""
    s = round_prism([(0, 0), (92, 0), (92, 24), (0, 24)], 2, 0, 7.6)
    cut = [cyl((2.8 + 0.1 * i) / 2, -1, 9, 7 + 9 * i, 17) for i in range(7)] + [cyl((2.5 + 0.1 * i) / 2, -1, 9, 7 + 9 * i, 7) for i in range(4)]
    cut += [box(44 + 9 * i, 44 + 9 * i + w, -1, 11, -1, 9) for i, w in enumerate((3.4, 4.5, 4.6, 4.7))]
    cut += [box(79, 90, -1, 11, 1.6, 6.0)]
    return s.cut(cut)

print("files to make:", flush=True)
pd = os.path.join(OUT, "print"); os.makedirs(pd, exist_ok=True)
for old in [f for f in os.listdir(pd) if f.endswith(".stl")]: os.remove(os.path.join(pd, old))      # no stale files
sp_lo, sp_up = K.spacer(True), K.spacer(False)
for n, s in (("latch_fork_half_lower", K.fork_half_print(False)), ("latch_fork_half_upper", K.fork_half_print(True)), ("latch_pawl", K.pawl(S)), ("latch_spacer_lower", sp_lo), ("latch_spacer_upper", sp_up), ("latch_spacer_fork", K.spacer(fork=True)), ("latch_fork_plunger", K.fork_plunger_print()),
             (f"latch_body_{S}", K.body(S)),
             ("payload_striker", rotz(yoke(), -P["payload_dir"])), ("fit_coupon", coupon())): stl(n, s)
s = seat(); s.rotate(V(0, 0, 0), V(1, 0, 0), 180); stl("payload_seat", s)
s = dome(); stl("payload_dome_tpu", s)
# only for pawls printed before the pad was part of them: glue one on each, the foot round the end of the tail
if K.pad_t(S): stl("latch_pawl_pad", K.pawl_pad(S))
flat = dict(deck_bottom=(bd, 1), deck_top=(td, 1), rib=(lay_xz(rb), 8), rim_arc=(rotz(arc, 67.5), 4), splice=(rotz(sp, 112.5), 8), bulkhead=(lay_xz(bk), 1),
            adapter_lower=(adapter(0), 1), adapter_upper=(adapter(1), 1), **{f"latch_lid_{S}": (K.lid(S), 4)}, test_stand=(stand(), 1))
d = os.path.join(OUT, "laser"); os.makedirs(d, exist_ok=True)
for old in [f for f in os.listdir(d) if f.endswith(".dxf")]: os.remove(os.path.join(d, old))      # no stale files from older layouts
W = {}
for n, (s, q) in flat.items():
    w = flat_wires(s); bb = Part.makeCompound(w).BoundBox; W[n] = (w, bb, q)
    write_dxf(os.path.join(d, f"{n}_x{q}.dxf"), dxf_edges(w, -bb.XMin, -bb.YMin))
    print(f"  laser/{n}_x{q}.dxf  {bb.XLength:.0f} x {bb.YLength:.0f} mm, qty {q}", flush=True)

# whole sheets for several sheet or laser bed sizes: shelf packing, a part is turned 90 deg when that fits better,
# the four rim arcs nest into each other as one block
GAP = 4.0
def turned(wires):
    out = []
    for w in wires:
        w = w.copy(); w.rotate(V(0, 0, 0), V(0, 0, 1), 90); out.append(w)
    return out
def arc_block(n=4):
    w, bb, _ = W["rim_arc"]; pitch = P["rim_r1"] - P["rim_r0"] + 12.0; out = []
    for i in range(n):
        for wi in w:
            wi = wi.copy(); wi.translate(V(0, i * pitch, 0)); out.append(wi)
    return out
def nest(names, sheet):
    """part names (repeated for copies) -> one list of DXF entities per sheet"""
    items = []
    for n in names:
        w = arc_block() if n == "rim_arc_block" else W[n][0]
        items.append((n, w, Part.makeCompound(w).BoundBox))
    items.sort(key=lambda it: -it[2].XLength * it[2].YLength)
    sheets = []                                        # dict(shelves=[[y, height, next x]], top, ents)
    def opts(w, b):
        t = turned(w); return [(w, b), (t, Part.makeCompound(t).BoundBox)]
    for n, w, bb in items:
        o = opts(w, bb); placed = False
        for sh in sheets:
            for ww, b in o:                            # an existing shelf
                for shelf in sh["shelves"]:
                    if shelf[2] + b.XLength + GAP <= sheet[0] and b.YLength <= shelf[1] + 0.01:
                        sh["ents"] += dxf_edges(ww, shelf[2] - b.XMin, shelf[0] - b.YMin); shelf[2] += b.XLength + GAP; placed = True; break
                if placed: break
            if placed: break
            fit = [(b.YLength, k) for k, (ww, b) in enumerate(o) if sh["top"] + b.YLength + GAP <= sheet[1] and b.XLength + 2 * GAP <= sheet[0]]
            if fit:                                    # a new shelf on this sheet, in the lower orientation
                ww, b = o[min(fit)[1]]; y = sh["top"]
                sh["shelves"].append([y, b.YLength, 2 * GAP + b.XLength]); sh["top"] = y + b.YLength + GAP
                sh["ents"] += dxf_edges(ww, GAP - b.XMin, y - b.YMin); placed = True; break
        if not placed:                                 # a new sheet
            fit = [(b.YLength, k) for k, (ww, b) in enumerate(o) if b.YLength + 2 * GAP <= sheet[1] and b.XLength + 2 * GAP <= sheet[0]]
            if not fit: raise RuntimeError(f"{n} does not fit on {sheet[0]} x {sheet[1]}")
            ww, b = o[min(fit)[1]]
            sheets.append(dict(shelves=[[GAP, b.YLength, 2 * GAP + b.XLength]], top=2 * GAP + b.YLength, ents=dxf_edges(ww, GAP - b.XMin, GAP - b.YMin)))
    return [sh["ents"] for sh in sheets]
ply = ["deck_bottom", "deck_top", "bulkhead", "adapter_lower", "adapter_upper", "rim_arc_block"] + ["rib"] * 8 + ["splice"] * 8 + [f"latch_lid_{S}"] * 4
for sw, shh in ((600, 400), (900, 600), (1220, 610), (1300, 900)):
    out = nest(ply, (sw, shh))
    for i, e in enumerate(out, 1): write_dxf(os.path.join(d, f"ply3mm_{sw}x{shh}_{i}of{len(out)}.dxf"), e)
    print(f"  laser/ply3mm_{sw}x{shh}_*.dxf: {len(out)} sheet(s)", flush=True)
for sw, shh in ((305, 305), (600, 400)):
    out = nest(["test_stand"] + [f"latch_lid_{S}"] * 2, (sw, shh))
    for i, e in enumerate(out, 1): write_dxf(os.path.join(d, f"bench_acrylic_{sw}x{shh}_{i}of{len(out)}.dxf"), e)
    print(f"  laser/bench_acrylic_{sw}x{shh}_*.dxf: {len(out)} sheet(s), test stand and two clear lids", flush=True)

# ------------------------------------------------------------------ documents
def transparency(name, group):
    return 60 if group == "Payload" else 65 if name.startswith("Lid") else 0

def new_doc(name, parts):
    doc = App.newDocument(name); grp = {}
    for n, s, col, g, _ in parts:
        if g not in grp: grp[g] = doc.addObject("App::DocumentObjectGroup", g)
        o = doc.addObject("Part::Feature", n); o.Shape = s; grp[g].addObject(o)
        if App.GuiUp:
            o.ViewObject.ShapeColor = col
            o.ViewObject.Transparency = transparency(n, g)
    doc.recompute(); return doc

def write_view_data(path, parts):
    """`freecadcmd` has no GUI, so FreeCAD saves the shapes and no view data at all: opened in the FreeCAD window the
    file is grey and every part is hidden. Put the view data into the saved file by hand. An .FCStd is a zip; the
    window reads `GuiDocument.xml` from it, with one entry per object, and each object's colour in its own little
    binary file (App::PropertyMaterialList version 3: the count, then one material of 72 bytes). Everything but the
    diffuse colour and the transparency is FreeCAD 1.0's default material, copied from a file it saved itself; get
    the layout wrong and FreeCAD drops the whole lot, colours and visibility with it."""
    import struct, zipfile
    DEFAULT_UUID = b"7f9fd73b-50c9-41d8-b7b2-575a030c1eeb"
    def material(col, transp):
        r, g, b = (max(0, min(255, int(round(v * 255)))) for v in col)
        return (struct.pack("<I", 1)
                + bytes((0xFF, 0x55, 0x55, 0x55))        # ambient, as [alpha, blue, green, red]
                + bytes((0x00, b, g, r))                 # diffuse: the part's colour
                + bytes((0xFF, 0x88, 0x88, 0x88))        # specular
                + bytes((0xFF, 0x00, 0x00, 0x00))        # emissive
                + struct.pack("<ffII", 0.9, transp / 100.0, 0, 0)
                + struct.pack("<I", len(DEFAULT_UUID)) + DEFAULT_UUID)
    mats, views = {}, []
    for n, _, col, g, _ in parts:
        t = transparency(n, g); f = f"ShapeAppearance{len(mats) or ''}"; mats[f] = material(col, t)
        views.append(f"""        <ViewProvider name="{n}" expanded="0">
            <Properties Count="3" TransientCount="0">
                <Property name="ShapeAppearance" type="App::PropertyMaterialList" status="1">
                    <MaterialList file="{f}" version="3"/>
                </Property>
                <Property name="Transparency" type="App::PropertyPercent" status="1">
                    <Integer value="{t}"/>
                </Property>
                <Property name="Visibility" type="App::PropertyBool" status="1">
                    <Bool value="true"/>
                </Property>
            </Properties>
        </ViewProvider>""")
    for g in dict.fromkeys(p[3] for p in parts):                      # the groups: visible, nothing to colour
        views.append(f"""        <ViewProvider name="{g}" expanded="0">
            <Properties Count="1" TransientCount="0">
                <Property name="Visibility" type="App::PropertyBool" status="1">
                    <Bool value="true"/>
                </Property>
            </Properties>
        </ViewProvider>""")
    # FreeCAD's reader wants all three blocks: it reads Expand because the HasExpansion attribute is there, and
    # Camera whether or not there is one. Leave either out and it gives up on the file, silently but for one line.
    cam = ("OrthographicCamera {&#10;  viewportMapping ADJUST_CAMERA&#10;  position 0 0 1&#10;  orientation 0 0 1  0&#10;"
           "  nearDistance 0.999&#10;  farDistance 10.01&#10;  aspectRatio 1&#10;  focalDistance 5&#10;  height 400&#10;&#10;}&#10;")
    xml = ("<?xml version='1.0' encoding='utf-8'?>\n<!-- Written by castor-cad/payload_rig.py: FreeCAD run without a"
           " window saves no view data -->\n<Document SchemaVersion=\"1\" HasExpansion=\"1\">\n    <Expand />\n"
           f"    <ViewProviderData Count=\"{len(views)}\">\n" + "\n".join(views) +
           f"\n    </ViewProviderData>\n    <Camera settings=\"{cam}\"/>\n</Document>\n")
    old = zipfile.ZipFile(path)
    keep = [(i, old.read(i.filename)) for i in old.infolist() if i.filename not in mats and i.filename != "GuiDocument.xml"]
    old.close()
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        for i, data in keep: z.writestr(i, data)
        z.writestr("GuiDocument.xml", xml)
        for f, data in mats.items(): z.writestr(f, data)
import Import
doc = new_doc("CASTOR_payload_rig", PARTS)
Import.export([o for o in doc.Objects if o.TypeId == "Part::Feature"], os.path.join(OUT, "CASTOR_payload_rig.step"))

def pose(tag, theta, phi, rod, bar_y, dx):
    m = K.moving(theta, phi, S); hw = K.hardware(S, T); out = []
    sol = SOL_STEP or hw["Solenoid"][0]
    def t(s): s = s.copy(); s.translate(V(dx, 0, 0)); return s
    out.append((f"Body_{tag}", t(K.body(S)), C["abs"], tag, 0))
    out += [(f"{k}_{tag}", t(v), dict(fork=C["fork"], pawl=C["pawl"]).get(k, C["steel"]), tag, 0) for k, v in m.items()]
    out += [(f"Solenoid_{tag}", t(sol), C["sol"], tag, 0)]
    if rod: out.append((f"Rod_{tag}", t(Part.makeCylinder(1.5, rod, V(K.sol_x0(S) + K.SOLENOIDS[S]["l"] + K.SOLENOIDS[S]["rod"], K.TAIL_Y, K.ZM), V(1, 0, 0))), C["red"], tag, 0))
    out += [(f"Pivots_{tag}", t(hw["Pivots"][0]), C["steel"], tag, 0)]
    if bar_y is not None: out.append((f"Bar_{tag}", t(K.bar(bar_y, 12.0)), C["cable"], tag, 0))
    return out
# as far as the rod can turn the pawl: its whole stroke less the clearance it crosses before it touches the pad
PHI_ROD = K.rod_phi(K.SOLENOIDS[S]["stroke"] - K.rod_gap(S), S)
POSE_DX = 110.0                                                # side by side, clear of each other (the latch is 103 mm long)
POSES = (pose("1_latched", 0, 0, 0, 0.2, 0) + pose("2_tripped", 0, PHI_ROD, K.SOLENOIDS[S]["stroke"], 0.2, POSE_DX)
         + pose("3_open", K.L["theta_open"], 0, 0, 19.0, 2 * POSE_DX))
ldoc = new_doc("CASTOR_latch", POSES)
rig_f, latch_f = os.path.join(OUT, "CASTOR_payload_rig.FCStd"), os.path.join(OUT, "CASTOR_latch.FCStd")
ldoc.saveAs(latch_f); doc.saveAs(rig_f)
if not App.GuiUp:                                              # the window sets these itself; freecadcmd cannot
    write_view_data(latch_f, POSES); write_view_data(rig_f, PARTS)
if App.GuiUp:
    import FreeCADGui as Gui
    for dn, view in (("CASTOR_latch", "viewTop"), ("CASTOR_payload_rig", "viewIsometric")):
        App.setActiveDocument(dn); Gui.ActiveDocument = Gui.getDocument(dn)
        getattr(Gui.ActiveDocument.ActiveView, view)(); Gui.SendMsgToActiveView("ViewFit")
if os.environ.get("RIG_SHOTS"):
    import render; importlib.reload(render)
    def it(keep=lambda n, g: True):
        return [(s, c, 0.35 if n.startswith("Lid") else (0.3 if g == "Payload" else 1.0)) for n, s, c, g, _ in PARTS if keep(n, g) and s.Volume > 0]
    def out(n): return os.path.join(OUT, n + ".png")
    iso, up = (1, -1.15, 0.85), (0, 0, 1)
    nopay = lambda n, g: g != "Payload"
    render.picture(out("payload_rig_iso"), it(), iso, up, zoom=1.25)
    render.picture(out("payload_rig_top"), it(nopay), (0, 0, 1), (0, 1, 0), zoom=1.1)
    render.picture(out("payload_rig_bottom"), it(lambda n, g: g not in ("Payload", "PayloadAdapter")), (0.25, -0.5, -1), (0, 1, 0), zoom=1.2)
    render.picture(out("payload_rig_front"), it(), (0, -1, 0), up, zoom=1.2)
    a0 = math.radians(P["payload_dir"])
    keep = lambda n, g: g in ("Latch_payload", "PayloadSeats", "PayloadAdapter") or n == "Bulkhead"
    render.picture(out("payload_latch"), it(keep), (-math.sin(a0) + 0.35, math.cos(a0), 0.35), up, zoom=1.35)
    render.picture(out("cable_latch"), it(lambda n, g: n in ("Rib_0", "DRing_0", "Rope_0") or g == "Latch_cable0" or n.startswith("Rim_0")), (0.25, -1, 0.35), up, focus=(268, 0, 40), scale=52)
    render.picture(out("latch_poses"), [(s, c, 1.0) for n, s, c, g, _ in POSES], (0, 0, 1), (0, 1, 0), size=(2700, 760), zoom=2.1)
    # exploded view for assembly: parts stacked along z in build order
    m0 = K.moving(sol=S); hw0 = K.hardware(S, T)
    def at(shape, x, y, z0):
        sh = shape.copy(); sh.translate(V(x, y, z0)); return sh
    lo_sp, up_sp = K.spacer(True), K.spacer(False)
    wsh = K.cyl(3.4, 0, K.L["washer"]).cut(K.cyl(1.6, -1, 1))
    q = K.Q
    E = [(K.body(S), C["abs"], 0), (hw0["Solenoid"][0], C["sol"], 0), (m0["fork_spring"], C["steel"], 6), (m0["fork_plunger"], C["fork"], 12),
         (at(wsh, 0, 0, K.ZF - K.L["washer"]), C["al"], 14), (at(wsh, q[0], q[1], K.Z0), C["al"], 14),
         (at(lo_sp, q[0], q[1], K.Z0 + K.L["washer"]), C["al"], 17), (m0["pawl_spring"], C["steel"], 20),
         (K.fork_half(False), C["fork"], 24), (m0["pawl"], C["pawl"], 26), (m0["bearing"], C["steel"], 30), (m0["bearing_pin"], C["steel"], 40),
         (K.fork_half(True), C["fork"], 36), (at(up_sp, q[0], q[1], K.Z1 - K.L["washer"] - up_sp.BoundBox.ZLength), C["al"], 40),
         (at(wsh, 0, 0, K.ZF + K.L["fork_t"]), C["al"], 42), (at(K.spacer(fork=True), 0, 0, K.ZF + K.L["fork_t"] + K.L["washer"]), C["al"], 44), (at(wsh, q[0], q[1], K.Z1 - K.L["washer"]), C["al"], 42),
         (hw0["Pivots"][0], C["steel"], 50), (K.lid(S), C["lid"], 62)]
    ex = []
    for sh, col, dz in E:
        sh = sh.copy(); sh.translate(V(0, 0, dz)); ex.append((sh, col, 0.55 if col == C["lid"] else 1.0))
    render.picture(out("latch_exploded"), ex, (0.45, -1.0, 0.55), (0, 0, 1), size=(2000, 2400), zoom=1.1)
    render.picture(out("latch_open_inside"), [(s, c, 1.0) for n, s, c, g, _ in pose("in", 0, 0, 0, 0.2, 0) if not n.startswith("Lid")]
                   + [(K.lid(S), C["lid"], 0.25)], (0.35, -0.6, 1.0), (0, 1, 0), size=(2000, 1500), zoom=1.3)
print("done", flush=True)
