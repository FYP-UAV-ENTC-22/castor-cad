# CASTOR release latch: one flat "car door" latch used for the cables AND the payload.
# Moving parts: fork (two printed halves with a 623ZZ ball bearing between them), pawl, the fork's spring plunger
# (a 3 mm steel pin), the pawl's torsion spring, and the solenoid's rod. Nothing is powered while it holds.
#
#   bar (cable ring or payload striker) -> trapped in the fork's throat
#   load tries to turn the fork         -> the bearing on the fork's nose rolls against the pawl
#   pawl leans through its own pivot    -> the solenoid only tips the pawl aside, it never carries the load
#   fork plunger                        -> pushes the fork open as soon as the pawl lets go, even with no load
#   pawl torsion spring (on its pivot)  -> holds the pawl in, against its stop, softly
#
# Frame: x-y is the plane of the mechanism, +y = out of the mouth = load direction, z = thickness.
# z = 0 is the outer face of the back plate (the face bolted to a rib). Units mm. Drawn latched.
import math
import Part
from FreeCAD import Vector as V

L = dict(
    bar_d=3.0,              # ring wire / striker pin
    a=8.0,                  # bar centre to fork pivot
    throat=3.4,             # fork slot for the bar
    b=22.0,                 # bearing centre to fork pivot
    brg_od=10.0, brg_w=4.0,                  # 623ZZ: 3 x 10 x 4
    boss=0.25, boss_d=5.0,  # raised ring on each pocket face: touches only the bearing's inner race
    alpha=24.0,             # pawl strut lean from +y, deg
    c=14.0,                 # pawl pivot to contact point
    draw=1.0,               # contact face tilt: the load pulls the pawl INTO engagement, deg
    engage=1.6,             # how far the pawl reaches past the contact line
    d=17.0,                 # pawl pivot to solenoid rod: the 3 mm stroke then holds the pawl out past the first roll-off
    bore=3.2, press=2.9,    # running hole and press-fit hole for 3 mm steel pins
    back=2.8, lid=3.0,      # back plate, laser-cut lid
    cheek=2.5,              # each fork half outside the bearing pocket
    nose_r=7.5,             # round boss around the bearing on both cheeks
    washer=0.5, pawl_t=3.6,
    theta_open=58.0,        # the fork lands on its stop (the top of the pawl plunger's channel) about here
    slot=4.0,               # mouth slot in the plates
)
D2R = math.pi / 180
A, B = L["a"], L["b"]
R_B = L["brg_od"] / 2
_s, _c = math.sin(L["alpha"] * D2R), math.cos(L["alpha"] * D2R)
Q = (-B - (R_B + L["c"]) * _s, -(R_B + L["c"]) * _c)          # pawl pivot
U = (_s, _c)                                                   # pawl pivot -> bearing centre
TH = (_c, -_s)                                                 # along the contact face, to the right
PK = L["brg_w"] / 2 + L["boss"] + 0.1                          # half width of the bearing pocket
L["fork_t"] = 2 * (PK + L["cheek"])
L["cavity"] = L["fork_t"] + 2 * L["washer"] + 0.2
Z0 = L["back"]                                                 # cavity floor
Z1 = Z0 + L["cavity"]                                          # cavity roof
ZT = Z1 + L["lid"]                                             # outer face of the lid
ZF = Z0 + (L["cavity"] - L["fork_t"]) / 2                      # underside of the fork
ZM = Z0 + L["cavity"] / 2                                      # mid plane: bearing, pawl, plungers, solenoid rod
TAIL_Y = Q[1] - L["d"]
TAIL_W = 5.0

# posts: (x, y, kind). "mount" = M3 bolt through lid, post, back plate and rib. "lid" = M3 self-tapping screw in the post.
POSTS = [(20.5, 12.5, "lid"), (-14.0, 13.2, "lid"), (20.0, -14.0, "mount"),
         (-37.5, -22.5, "mount"), (0.0, -29.5, "mount")]
MOUNT = [(x, y) for x, y, k in POSTS if k == "mount"]
R_POST = 3.6

# spring plungers: a 3 mm steel pin pushed by a compression spring, both in a channel closed by the lid
H_FLAT = 5.5                       # the fork's underside is flat, this far below the pivot
PIN_R = 1.5
FP = dict(x=8.0, pin=14.0, seat=-28.0, mouth=-8.0)                          # fork plunger, pushes up on the flat
SPRINGS = dict(fork=dict(od=3.0, wire=0.30, free=18.0, coils=13))           # active coils
# pawl torsion spring: coil round the pawl's pin under the pawl, one leg in a hole in the tail, one against a small post
TS = dict(wire=0.35, coil_id=3.3, coils=4, free_angle=90.0, leg_move=270.0, leg_fix=310.0, r_move=6.5, r_post=6.5, post_r=1.2)
CH = 3.3                           # channel width for a 3 mm pin and a 3 mm spring
WALL = 1.5

# solenoids: body length, height (y), thickness (z), rod tip ahead of the body at rest, stroke, mass
SOLENOIDS = {
    "mini": dict(l=20.5, h=12.0, t=11.0, rod=4.4, stroke=3.0, rod_d=3.0, back_len=5.0, back_r=2.0, mass=12.6),      # ZHO-0420S-05A4.5
    "jf0530": dict(l=30.0, h=16.0, t=15.0, rod=11.0, stroke=5.0, rod_d=5.0, back_len=16.0, back_r=3.0, mass=39.0),  # JF-0530B, measure yours
}


# ------------------------------------------------------------------ helpers
def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))

def cyl(r, z0, z1, x=0.0, y=0.0):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0))

def prism(pts, z0, z1):
    w = [V(x, y, z0) for x, y in pts]
    return Part.Face(Part.makePolygon(w + [w[0]])).extrude(V(0, 0, z1 - z0))

def round_prism(pts, r, z0, z1):
    """prism with every vertical edge rounded by up to r"""
    s = prism(pts, z0, z1)
    edges = [e for e in s.Edges if abs(e.Vertexes[0].Z - e.Vertexes[-1].Z) > 1e-6]
    try:
        return s.makeFillet(r, edges)
    except Exception:
        return s

def rot(s, deg, p=(0.0, 0.0)):
    s = s.copy(); s.rotate(V(p[0], p[1], 0), V(0, 0, 1), deg); return s

def pawl_pt(s, h):
    """pawl coordinates: s to the right along the contact face, h along the strut from the pivot"""
    return (Q[0] + s * TH[0] + h * U[0], Q[1] + s * TH[1] + h * U[1])

def pin(p, d, length, r=1.5):
    """steel pin from point p along direction d, with rounded ends"""
    p, d = V(*p), V(*d); d.normalize()
    s = Part.makeCylinder(r, length - 2 * 0.6, p + d * 0.6, d)
    s = s.fuse([Part.makeCone(r - 0.6, r, 0.6, p, d), Part.makeCone(r, r - 0.6, 0.6, p + d * (length - 0.6), d)])
    return s

def spring(p, d, length, od, wire):
    """helical compression spring from p along d (closed ends not drawn)"""
    p, d = V(*p), V(*d); d.normalize()
    n = max(3.0, length / max(wire * 2.2, 0.6))
    r = od / 2 - wire / 2
    h = Part.makeHelix(length / n, length, r)
    prof = Part.Wire(Part.makeCircle(wire / 2, V(r, 0, 0), V(0, 1, 0)))
    s = Part.Wire(h).makePipeShell([prof], True, True)
    s.rotate(V(0, 0, 0), V(0, 0, 1).cross(d) if abs(d.z) < 0.999 else V(1, 0, 0), math.degrees(V(0, 0, 1).getAngle(d)))
    s.translate(p); return s


# ------------------------------------------------------------------ moving parts (latched pose)
def fork():
    """both halves together, split at the mid plane. The halves are mirror images: print one of each."""
    z0, z1 = ZF, ZF + L["fork_t"]
    g = L["throat"] / 2
    s = cyl(6.0, z0, z1)
    s = s.fuse([
        # prongs; the underside is one straight face at y = -H_FLAT for the fork plunger
        round_prism([(-2.5, -H_FLAT), (18.2, -H_FLAT), (19.8, -3.9), (19.8, 4.0), (14.0, 4.0), (13.4, 7.8), (-3, 7.8)], 1.0, z0, z1),
        # arm from the hub to the nose, and the round nose that carries the bearing pin in both cheeks
        prism([(-2.5, -H_FLAT), (-14.5, -5.2), (-B, -L["nose_r"]), (-B, L["nose_r"]), (0, 7.6)], z0, z1),
        cyl(L["nose_r"], z0, z1, -B, 0)])
    cut = [box(6.9, 25, -g, g, z0 - 1, z1 + 1), cyl(g, z0 - 1, z1 + 1, 6.9, 0),          # throat
           box(13.4, 25, -g, 8, z0 - 1, z1 + 1),                                          # upper prong is shorter
           cyl(L["bore"] / 2, z0 - 1, z1 + 1)]                                            # pivot hole
    # bearing pocket in the middle layer, open towards the pawl and at the tip
    r = R_B + 0.5
    cut += [cyl(r, ZM - PK, ZM + PK, -B, 0), box(-40, -B, -12, r, ZM - PK, ZM + PK), box(-B - r, -B + r, -12, 0, ZM - PK, ZM + PK),
            cyl(L["press"] / 2, z0 - 1, z1 + 1, -B, 0)]
    s = s.cut(cut)
    rings = [cyl(L["boss_d"] / 2, ZM + sg * PK - (L["boss"] if sg > 0 else 0), ZM + sg * PK + (0 if sg > 0 else L["boss"]), -B, 0)
             .cut(cyl(L["press"] / 2, 0, 20, -B, 0)) for sg in (-1, 1)]
    s = s.fuse(rings)
    # lead-in on both prong tips
    s = s.cut(prism([(13.4, 1.0), (10.9, 1.69), (13.4, 3.0)], z0 - 1, z1 + 1))
    s = s.cut(prism([(19.9, -3.0), (17.6, -1.69), (19.9, -1.0)], z0 - 1, z1 + 1))
    return s.removeSplitter()

def fork_half(upper=False):
    """one half as it sits in the latch (upper=False: the half next to the back plate)"""
    return fork().common(box(-60, 60, -60, 60, ZM, ZF + L["fork_t"] + 1) if upper else box(-60, 60, -60, 60, ZF - 1, ZM))

def fork_half_print(upper=False):
    """the same half lying on its outer face, mating face (pocket and raised ring) up"""
    h = fork_half(upper)
    if upper: h.rotate(V(0, 0, ZM), V(1, 0, 0), 180)
    b = h.BoundBox; h.translate(V(0, 0, -b.ZMin)); return h

def bearing():
    return cyl(R_B, ZM - 2, ZM + 2, -B, 0).cut(cyl(1.5, ZM - 3, ZM + 3, -B, 0))

def pawl():
    z0, z1 = ZM - L["pawl_t"] / 2, ZM + L["pawl_t"] / 2
    e, c = L["engage"], L["c"]
    t = math.tan(L["draw"] * D2R)
    tip = [pawl_pt(-3.4, 0), pawl_pt(-3.4, c - 3.4 * t), pawl_pt(e - 0.3, c + (e - 0.3) * t), pawl_pt(e, c - 0.3), pawl_pt(e, c - 1.6),
           pawl_pt(2.6, c - 7.5), pawl_pt(3.0, 0)]
    tail = round_prism([(Q[0] - TAIL_W / 2, Q[1]), (Q[0] - TAIL_W / 2, TAIL_Y - 4), (Q[0] + TAIL_W / 2, TAIL_Y - 4),
                        (Q[0] + TAIL_W / 2, Q[1])], 1.0, z0, z1)
    s = cyl(4.2, z0, z1, *Q).fuse([prism(tip, z0, z1), tail])
    s = s.cut(cyl(L["bore"] / 2, z0 - 1, z1 + 1, *Q))
    s = s.cut(cyl(1.0, z0 - 1, z1 + 1, Q[0], TAIL_Y - 2.2))                               # hole for a manual pull string
    a = math.radians(TS["leg_move"])
    s = s.cut(cyl(0.45, z0 - 1, z1 + 1, Q[0] + TS["r_move"] * math.cos(a), Q[1] + TS["r_move"] * math.sin(a)))   # torsion spring leg
    return s.removeSplitter()

def fork_plunger_y(theta):
    """centre of the fork plunger's round end, touching the fork's flat underside (flat at H_FLAT, plunger line x = FP x)"""
    t = theta * D2R
    return (FP["x"] * math.sin(t) - H_FLAT - PIN_R) / math.cos(t)

def fork_lever(theta):
    """lever of the plunger's push about the fork pivot, mm (no friction)"""
    t = theta * D2R
    return (FP["x"] - (H_FLAT + PIN_R) * math.sin(t)) / math.cos(t)

def plungers(theta=0.0, phi=0.0):
    """pins and springs in a given pose: name -> shape"""
    yf = fork_plunger_y(theta)
    f = SPRINGS["fork"]
    fp = Part.makeCylinder(PIN_R, FP["pin"] - PIN_R - 0.6, V(FP["x"], yf + PIN_R - FP["pin"] + 0.6, ZM), V(0, 1, 0))
    fp = fp.fuse([Part.makeSphere(PIN_R, V(FP["x"], yf, ZM)),
                  Part.makeCone(PIN_R - 0.6, PIN_R, 0.6, V(FP["x"], yf + PIN_R - FP["pin"], ZM), V(0, 1, 0))])
    out = dict(fork_pin=fp)
    out["fork_spring"] = spring((FP["x"], FP["seat"], ZM), (0, 1, 0), yf + PIN_R - FP["pin"] - FP["seat"], f["od"], f["wire"])
    out["pawl_spring"] = torsion_spring(phi)
    return out

TS_Z1 = ZM - L["pawl_t"] / 2 - 0.05                             # top of the coil, just under the pawl
TS_Z0 = TS_Z1 - (TS["coils"] + 1) * TS["wire"]
def ts_post():
    """post the fixed leg rests against: its side touches the leg, on the leg's counter-clockwise side"""
    a = math.radians(TS["leg_fix"] + math.degrees(math.asin((TS["post_r"] + TS["wire"] / 2 + 0.02) / TS["r_post"])))
    return (Q[0] + TS["r_post"] * math.cos(a), Q[1] + TS["r_post"] * math.sin(a))

def torsion_spring(phi=0.0):
    """coil on the pawl pin, legs drawn straight: the moving leg turns with the pawl and ends in its hole"""
    w = TS["wire"]; rc = TS["coil_id"] / 2 + w / 2
    h = Part.makeHelix(w * 1.05, TS_Z1 - TS_Z0 - w, rc)
    prof = Part.Wire(Part.makeCircle(w / 2, V(rc, 0, 0), V(0, 1, 0)))
    coil = Part.Wire(h).makePipeShell([prof], True, True); coil.translate(V(Q[0], Q[1], TS_Z0 + w / 2))
    def leg(ang, r, z, up):
        a = math.radians(ang); d = V(math.cos(a), math.sin(a), 0)
        p0 = V(Q[0], Q[1], z) + d * rc
        s = Part.makeCylinder(w / 2, r - rc, p0, d)
        if up: s = s.fuse(Part.makeCylinder(w / 2, 2.0, p0 + d * (r - rc), V(0, 0, 1)))
        return s
    return coil.fuse([leg(TS["leg_move"] + phi, TS["r_move"], TS_Z1 - w / 2, True), leg(TS["leg_fix"], TS["r_post"] + 1.5, TS_Z0 + w / 2, False)])

def torsion_torque(phi=0.0):
    """clockwise torque on the pawl, N mm"""
    d = TS["wire"]; D = TS["coil_id"] + d
    k = 200e3 * d ** 4 / (64 * D * TS["coils"])
    wind = TS["free_angle"] - (TS["leg_fix"] - TS["leg_move"]) + phi
    return k * math.radians(wind), k

def moving(theta=0.0, phi=0.0):
    """fork opened by theta, pawl tipped by phi (both counter-clockwise, deg), with the plungers following"""
    out = dict(fork=rot(fork(), theta), bearing=rot(bearing(), theta), bearing_pin=rot(pin((-B, 0, ZF), (0, 0, 1), L["fork_t"]), theta),
               pawl=rot(pawl(), phi, Q))
    out.update(plungers(theta, phi))
    return out

def spring_len(theta=0.0):
    return fork_plunger_y(theta) + PIN_R - FP["pin"] - FP["seat"]


# ------------------------------------------------------------------ fixed parts
def outline(sol):
    """outer profile of back plate and lid"""
    k = SOLENOIDS[sol]
    xl = sol_x0(sol) - 3.0
    yb, yt = TAIL_Y - k["h"] / 2 - 2.6, TAIL_Y + k["h"] / 2 + 2.6
    return [(25.0, 16.8), (-17.5, 16.8), (-33.0, 11.5), (-37.5, 4.0), (-41.5, -21.5), (-42.5, yt), (xl, yt), (xl, yb),
            (6.0, yb), (13.5, -36.0), (20.0, -27.0), (25.0, -18.0)]

def sol_x0(sol):
    """left end of the solenoid body (rod points to +x and stops 0.4 mm short of the pawl tail)"""
    k = SOLENOIDS[sol]
    return Q[0] - TAIL_W / 2 - 0.4 - k["rod"] - k["l"]

def mouth(z0, z1):
    g = L["slot"] / 2
    return [box(A - g, A + g, -1.1, 30, z0, z1), cyl(g, z0, z1, A, -1.1),
            prism([(A - g, 9.0), (A - g - 5.5, 17.5), (A + g + 5.5, 17.5), (A + g, 9.0)], z0, z1)]

def tie_slots(sol, z0, z1):
    k = SOLENOIDS[sol]; xm = sol_x0(sol) + k["l"] / 2
    return [box(xm - 1.6, xm + 1.6, TAIL_Y + s * (k["h"] / 2 + 1.0) - 0.8, TAIL_Y + s * (k["h"] / 2 + 1.0) + 0.8, z0, z1) for s in (-1, 1)]

def channel(x0, x1, y0, y1, vertical):
    """U channel for a plunger: block = walls + floor, hole = the free space. The lid closes the top."""
    w = CH / 2; zf = ZM - w
    if vertical:
        blk = box(x0 - w - WALL, x0 + w + WALL, y0 - WALL, y1, 0, Z1)
        hole = box(x0 - w, x0 + w, y0, y1 + 1, zf, Z1 + 1)
    else:
        blk = box(x0, x1 + WALL, y0 - w - WALL, y0 + w + WALL, 0, Z1)
        hole = box(x0 - 1, x1, y0 - w, y0 + w, zf, Z1 + 1)
        blk = blk.cut(box(x0 - 1, x0 + 3.0, y0 - w - WALL - 1, y0 - w, zf, Z1 + 1))   # lead-in under the pin
    return blk, hole

def body(sol="mini"):
    k = SOLENOIDS[sol]
    x0, x1 = sol_x0(sol), sol_x0(sol) + k["l"]
    plate = round_prism(outline(sol), 1.5, 0, Z0)
    add = [cyl(R_POST, 0, Z1, x, y) for x, y, _ in POSTS]
    # rest stop for the pawl tail, joined to the left mount post
    add.append(box(-37.5, Q[0] - TAIL_W / 2 - 0.05, -26.8, -24.0, 0, Z1))
    # fork plunger channel
    fb, fh = channel(FP["x"], None, FP["seat"], FP["mouth"], True)
    add.append(fb)
    # stop for the open fork: the nose lands on its top face; joined to the lower mount post
    add.append(box(-14.5, -2.0, -30.5, -26.25, 0, Z1))
    # post for the torsion spring's fixed leg, lower than the pawl
    add.append(cyl(TS["post_r"], 0, TS_Z0 + 0.9, *ts_post()))
    # rims: stiffen the plate and keep fingers and dust out; the bottom stays open so that dirt can fall out
    add += [box(23.4, 25.0, -16.0, 12.0, 0, Z1), prism([(-17.0, 16.8), (-33.0, 11.5), (-32.5, 10.0), (-16.5, 15.2)], 0, Z1),
            prism([(-37.5, 4.0), (-41.4, -21.0), (-39.7, -21.0), (-35.9, 3.6)], 0, Z1)]
    # solenoid cradle
    h = k["h"] / 2 + 0.25
    ztop = min(Z1, Z0 + 6.5)
    g = k["back_r"] + 0.6
    add += [box(x0 - 2.6, x0 - 0.3, TAIL_Y - h, TAIL_Y - g, 0, ztop), box(x0 - 2.6, x0 - 0.3, TAIL_Y + g, TAIL_Y + h, 0, ztop),
            box(x0, x0 + 6, TAIL_Y + h, TAIL_Y + h + 1.6, 0, ztop), box(x0, x0 + 6, TAIL_Y - h - 1.6, TAIL_Y - h, 0, ztop),
            box(x1 - 6, x1 - 0.5, TAIL_Y - h - 1.6, TAIL_Y - h, 0, ztop),
            box(x1 + 0.3, x1 + 2.0, TAIL_Y - h, TAIL_Y - 3.6, 0, ztop)]
    s = plate.fuse(add)
    cut = mouth(-1, 30) + [fh]
    cut += [cyl(L["press"] / 2, 0.6, 30, 0, 0), cyl(L["press"] / 2, 0.6, 30, *Q)]                # blind press-fit seats for the pivots
    cut += [cyl(1.6, -1, 30, x, y) if kind == "mount" else cyl(1.35, 1.2, 30, x, y) for x, y, kind in POSTS]
    if k["t"] > L["cavity"]:                                                                     # solenoid thicker than the cavity
        floor = max(1.2, ZM - k["t"] / 2 - 0.15) if k["t"] < 13 else -1.0                        # big one: window right through
        cut.append(box(x0 - 0.3, x1 + 0.3, TAIL_Y - h, TAIL_Y + h, floor, Z0 + 0.001))
    cut += tie_slots(sol, -1, Z0 + 1)
    cut += [prism([(-9, -10), (-21, -8), (-24.5, -13), (-21.5, -21.0), (-9, -22.5), (-3.5, -18)], -1, Z0 + 1)]   # window: lighter, dirt falls out
    return s.cut(cut).removeSplitter()

def lid(sol="mini", t=None):
    k = SOLENOIDS[sol]; t = t or L["lid"]
    x0, x1 = sol_x0(sol), sol_x0(sol) + k["l"]; h = k["h"] / 2 + 0.25
    s = round_prism(outline(sol), 1.5, Z1, Z1 + t)
    cut = mouth(Z1 - 1, Z1 + t + 1)
    cut += [cyl(1.55, Z1 - 1, Z1 + t + 1, 0, 0), cyl(1.55, Z1 - 1, Z1 + t + 1, *Q)]
    cut += [cyl(1.6, Z1 - 1, Z1 + t + 1, x, y) for x, y, _ in POSTS]
    if k["t"] > L["cavity"]:
        cut.append(box(x0 - 0.3, x1 + 0.3, TAIL_Y - h, TAIL_Y + h, Z1 - 1, Z1 + t + 1))
    cut += tie_slots(sol, Z1 - 1, Z1 + t + 1)
    return s.cut(cut).removeSplitter()

def spacer(lower=False):
    """pawl spacers put the thin pawl in the middle layer; the lower one is shorter, the torsion coil sits on it"""
    hgt = (TS_Z0 - Z0 - L["washer"] - 0.05) if lower else (Z1 - L["washer"] - (ZM + L["pawl_t"] / 2) - 0.05)
    return cyl(2.4 if lower else 3.0, 0, hgt).cut(cyl(L["bore"] / 2, -1, hgt + 1))

def hardware(sol="mini", rib_t=3.0, theta=0.0, phi=0.0):
    """bought parts and the fixed pins: name -> (shape, mass g)"""
    k = SOLENOIDS[sol]; x0 = sol_x0(sol); x1 = x0 + k["l"]
    X = V(1, 0, 0)
    sol_s = box(x0, x1, TAIL_Y - k["h"] / 2, TAIL_Y + k["h"] / 2, ZM - k["t"] / 2, ZM + k["t"] / 2)
    rod_out = 0.0
    sol_s = sol_s.fuse([Part.makeCylinder(0.8 if sol == "mini" else 1.5, k["rod"] + rod_out, V(x1, TAIL_Y, ZM), X),
                        Part.makeCylinder(k["rod_d"] / 2, 0.9 if sol == "mini" else 8, V(x1 + k["rod"] + rod_out - (0.9 if sol == "mini" else 8), TAIL_Y, ZM), X),
                        Part.makeCylinder(k["back_r"], k["back_len"], V(x0 - k["back_len"], TAIL_Y, ZM), X)])
    pins = Part.makeCompound([pin((0, 0, 0.6), (0, 0, 1), PIVOT_LEN), pin((Q[0], Q[1], 0.6), (0, 0, 1), PIVOT_LEN)])
    wash = Part.makeCompound([cyl(3.4, z, z + L["washer"], *p).cut(cyl(1.6, z - 1, z + 1, *p))
                              for p, zs in (((0, 0), (ZF - L["washer"], ZF + L["fork_t"])),
                                            (Q, (Z0, Z1 - L["washer"]))) for z in zs])
    lo, up = spacer(True), spacer(False)
    spac = Part.makeCompound([lo.translated(V(Q[0], Q[1], Z0 + L["washer"])), up.translated(V(Q[0], Q[1], Z1 - L["washer"] - up.BoundBox.ZLength))])
    bolts = []
    for x, y, kind in POSTS:
        if kind == "mount":
            bolts.append(cyl(1.5, -rib_t - 2.6, ZT, x, y).fuse([cyl(2.75, ZT, ZT + 1.8, x, y), cyl(3.0, -rib_t - 2.4, -rib_t, x, y)]))
        else:
            bolts.append(cyl(1.5, 2.2, ZT, x, y).fuse(cyl(2.75, ZT, ZT + 1.8, x, y)))
    return dict(Solenoid=(sol_s, k["mass"]), Pivots=(pins, 1.6), Washers=(wash, 0.5), Spacers=(spac, 0.1),
                Bolts=(Part.makeCompound(bolts), 5.5))

PIVOT_LEN = round(ZT - 0.6)                                   # 3 mm dowel, pressed into the back plate, ends flush with the lid
BEARING_PIN_LEN = round(L["fork_t"])

def bar(y=0.2, length=24.0):
    return cyl(L["bar_d"] / 2, ZT / 2 - length / 2, ZT / 2 + length / 2, A, y)

def d_ring(y=0.2):
    """20 mm webbing D-ring (3 mm wire), flat side in the latch"""
    r = L["bar_d"] / 2; w = 20.0 / 2 + r; zc = ZT / 2
    s = bar(y, 2 * w)
    s = s.fuse([Part.makeSphere(r, V(A, y, zc - w)), Part.makeSphere(r, V(A, y, zc + w))])
    tor = Part.makeTorus(w, r, V(A, y, zc), V(1, 0, 0))
    half = box(A - 30, A + 30, y, y + 60, zc - 60, zc + 60)
    return s.fuse(tor.common(half))
