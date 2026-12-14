# CASTOR release latch: one flat "car door" latch used for the cables AND the payload.
# Moving parts: fork (two printed halves with a 623ZZ ball bearing between them), pawl, the fork's spring plunger
# (printed, with a pen-size spring), the pawl's torsion spring, and the solenoid's rod. Nothing is powered while it holds.
# Fixed: the printed body (back plate, posts, rims, stops and the walls round the solenoid merged into one outline with
# round inside corners) and the laser-cut lid.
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
# the lid sits 1.3 mm higher than the mechanism needs, so that it closes over the solenoid (13 mm, thicker than the
# 10.9 mm layer of fork and pawl) and holds it down; a printed spacer over the fork takes up the extra height
L["lid_raise"] = 1.3
Z1 = Z0 + L["cavity"] + L["lid_raise"]                         # cavity roof, the lid's underside
ZT = Z1 + L["lid"]                                             # outer face of the lid
ZF = Z0 + (L["cavity"] - L["fork_t"]) / 2                      # underside of the fork
ZM = Z0 + L["cavity"] / 2                                      # mid plane: bearing, pawl, plungers, solenoid rod
TAIL_Y = Q[1] - L["d"]
TAIL_W = 5.0
# Pad on the push face of the tail, at the end, where the solenoid's rod lands. The rod meets the pad instead of the
# tail, so the pad takes up most of the free run the rod would otherwise cross for nothing and more of the stroke is
# left to turn the pawl: with the JF-0530B's drawn 4.5 mm gap the rod runs out at 18.3 deg of swing and the fork needs
# 20.5, so the latch does not open all the way. Neither the solenoid nor the body moves: the gap in SOLENOIDS is still
# measured to the bare tail, and the tail's rest stop is above the pad. On a pawl printed without one, pawl_pad() is
# the same block to glue on.
#   t     thickness towards the solenoid, fitted on the bench: measure the gap from the push tip at rest to the tail
#         with the pawl on its stop and set t = gap - clear (2.5 suits the drawn JF-0530B; an M3 nut is 2.4 mm thick)
#   clear clearance wanted from the tip at rest, fit how far the fitted clearance may be off
#   h     height along the tail from its end, r corner round
#   lip   the glue-on block's foot round the tail's end, rel the relief hole at its inside corner
PAD = dict(t=2.5, clear=2.0, fit=0.6, h=8.0, r=0.8, lip=2.2, rel=1.2)

# posts: (x, y, kind). "mount" = M3 bolt through lid, post, back plate and rib. "lid" = M3 self-tapping screw in the post.
POSTS = [(20.5, 12.5, "lid"), (-14.0, 13.2, "lid"), (20.0, -14.0, "mount"),
         (-37.5, -22.5, "mount"), (0.0, -29.5, "mount")]
MOUNT = [(x, y) for x, y, k in POSTS if k == "mount"]
R_POST = 3.6

# fork plunger: a printed bar with a round nose, pushed by a compression spring, both in a U channel closed by the lid.
# The spring is ballpoint-pen size (wire 0.4, OD 4, free 20), so a pen spring or a cheap bought one fits.
# The plunger is taller than the spring, so a full-width tail runs back over the spring, under the lid: with the fork open
# 12 mm of the plunger is still in the channel (3.4 mm without the tail, where the tilted fork could tip and jam it). The
# tail does not touch the spring and ends short of the channel's end, so the spring's length and force do not change.
H_FLAT = 5.5                       # the fork's underside is flat, this far below the pivot
PL = dict(w=4.2, length=12.0, gap=0.3, tail=9.0, over=2.25, ch=0.3)        # plunger width, nose tip to spring face, gap to the lid, tail
                                                                            # length behind the spring face, its underside above ZM, edge chamfer
NOSE_R = PL["w"] / 2
FP = dict(x=8.0, seat=-28.0, mouth=-8.0)                                    # fork plunger line, spring seat, channel mouth
SPRINGS = dict(fork=dict(od=4.0, wire=0.40, free=20.0, coils=14))           # active coils; measure yours
# pawl torsion spring: coil round the pawl's pin under the pawl, one leg in a hole in the tail, one against a small post
TS = dict(wire=0.33, coil_id=3.3, coils=4, free_angle=90.0, leg_move=270.0, leg_fix=310.0, r_move=6.5, r_post=6.5, post_r=1.2)
CH = 4.6                           # channel width: the 4.2 mm plunger and springs up to 4.2 mm OD
WALL = 1.5
FILLET = 1.5                       # every inside corner where two walls of the body meet, seen from above
# the solenoid sits between continuous side walls, flush with the plate's edge, with its back stops and a front wall
# (slot for the rod) joined to them. The lid covers it from the back to 10 mm short of the push end and holds it down;
# the leads go down through a slot in the floor at the push end, or up through the lid's short window there. The
# return spring and back end stick out through a round notch at the back.
SOL_BOX = dict(wall=2.0, window=10.0)
# round window in the back plate under the fork arm: lighter, dirt falls out, a fingertip fits; both edges chamfered.
# It keeps 2 mm or more from the open stop, the torsion spring's post and the pawl's washer.
WIN = dict(x=-13.0, y=-14.5, d=18.0, ch=0.8)

# solenoids: body length, height (y), thickness (z), push tip ahead of the body at rest, stroke, tip diameter, back end
# behind the body at rest (length, radius; return spring radius and length), gap from the push tip to the BARE pawl tail
# at rest (what the body is drawn around; the pad on the tail leaves rod_gap() of it) and how far off that may be, mass
SOLENOIDS = {
    "mini": dict(l=20.5, h=12.0, t=11.0, rod=4.4, stroke=3.0, rod_d=3.0, back_len=5.0, back_r=2.0, spring_r=0.0, spring_len=0.0,
                 gap=0.4, gap_tol=0.2, mass=12.6),                                                                       # ZHO-0420S-05A4.5
    # JF-0530B from the JUCUI drawing: U frame 30 x 15.5 x 13 (two M3 holes 15 apart in a 30 x 13 face, not used), push
    # shaft 3 mm with a rubber bumper, M3 nut and dome nut (6.4 mm, 8.2 mm ahead of the frame at rest, 18 energized),
    # back end 6 mm with an 11 mm return spring, 19 mm behind the frame at rest. GrabCAD model (2026-12-07): O-ring 8 mm
    # across, cap nut 5.4 across flats, spring 10.9 (12 at its big end), circlip 10.8. A Solid Edge model (grabcad/JF-0530B.stp):
    # frame 30.25 x 15.5 x 13, tip 7.3 out, seal 7.6, spring 15 across and 14 long, back end 22.2 out. The largest of each
    # is drawn here, so the body fits either. Mass assumed. Measure yours.
    "jf0530": dict(l=30.0, h=15.5, t=13.0, rod=8.2, stroke=10.0, rod_d=6.4, back_len=22.5, back_r=3.0, spring_r=7.6, spring_len=14.0,
                   gap=4.5, gap_tol=2.0, mass=39.0),
}
DEFAULT_SOL = "jf0530"            # the one sold in Sri Lanka; the pawl's pad is drawn for it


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

# flat outlines (z = 0), merged so that parts meeting at a joint become one smooth outline
def f_poly(pts):
    w = [V(x, y, 0) for x, y in pts]
    return Part.Face(Part.makePolygon(w + [w[0]]))

def f_circ(r, x=0.0, y=0.0):
    return Part.Face(Part.Wire(Part.makeCircle(r, V(x, y, 0))))

def f_rect(x0, x1, y0, y1):
    return f_poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])

def f_round(f, r):
    """the same outline with its outside corners rounded by r"""
    return f.makeOffset2D(-r, join=0).makeOffset2D(r, join=0)

def f_union(faces):
    """union of flat faces at z = 0, one face per connected region (fused as thin solids: that merges reliably)"""
    sol = [a.extrude(V(0, 0, 1)) for f in faces for a in f.Faces]
    u = sol[0].fuse(sol[1:]).removeSplitter() if len(sol) > 1 else sol[0]
    return [f for f in u.Faces if f.BoundBox.ZMax < 1e-6]

def blend(faces, r):
    """union of flat faces with every inside corner rounded by r and no notch or sliver where two of them meet:
    each face grows by r, the union shrinks back by r. Outside corners and straight edges stay where they were."""
    return [f.makeOffset2D(-r, join=0) for f in f_union([a.makeOffset2D(r, join=0) for f in faces for a in f.Faces])]

def lift(faces, z0, z1):
    """extrude flat faces from z0 to z1"""
    out = [f.translated(V(0, 0, z0)).extrude(V(0, 0, z1 - z0)) for f in faces]
    return out[0].fuse(out[1:]).removeSplitter() if len(out) > 1 else out[0]

def section(solid, z):
    """the outline of a vertical prism at height z, as a flat face at z = 0"""
    f = Part.Face(solid.slice(V(0, 0, 1), z)[0]); f.translate(V(0, 0, -z)); return f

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
    s = lift(blend([
        f_circ(6.0).common(f_rect(-7, 7, -H_FLAT, 7)),                  # hub, flush with the flat underside
        # prongs; the underside is one straight face at y = -H_FLAT for the fork plunger
        f_round(f_poly([(-2.5, -H_FLAT), (18.2, -H_FLAT), (19.8, -3.9), (19.8, 4.0), (14.0, 4.0), (13.4, 7.8), (-3, 7.8)]), 1.0),
        # arm from the hub to the nose, and the round nose that carries the bearing pin in both cheeks
        f_poly([(-2.5, -H_FLAT), (-14.5, -5.2), (-B, -L["nose_r"]), (-B, L["nose_r"]), (0, 7.6)]),
        f_circ(L["nose_r"], -B, 0)], 1.0), z0, z1)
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

def pad_t(sol=DEFAULT_SOL):
    """pad thickness for this solenoid: PAD['t'], but never so thick that less than PAD['clear'] is left between the
    push tip at rest and the pad. The mini's tip rests 0.4 mm from the tail, so it gets no pad at all.
    sol=None: no pad, i.e. the pawl as it was printed before the pad existed."""
    return 0.0 if sol is None else max(0.0, min(PAD["t"], SOLENOIDS[sol]["gap"] - PAD["clear"]))

def pad_rect(sol=DEFAULT_SOL):
    """the pad seen from above: x of its push face, x of the tail's face, y of the tail's end, y of the pad's top"""
    return Q[0] - TAIL_W / 2 - pad_t(sol), Q[0] - TAIL_W / 2, TAIL_Y - 4, TAIL_Y - 4 + PAD["h"]

def pawl(sol=DEFAULT_SOL):
    z0, z1 = ZM - L["pawl_t"] / 2, ZM + L["pawl_t"] / 2
    e, c = L["engage"], L["c"]
    t = math.tan(L["draw"] * D2R)
    tip = [pawl_pt(-3.4, 0), pawl_pt(-3.4, c - 3.4 * t), pawl_pt(e - 0.3, c + (e - 0.3) * t), pawl_pt(e, c - 0.3), pawl_pt(e, c - 1.6),
           pawl_pt(2.6, c - 7.5), pawl_pt(3.0, 0)]
    tail = [f_round(f_rect(Q[0] - TAIL_W / 2, Q[0] + TAIL_W / 2, TAIL_Y - 4, Q[1]), 1.0)]
    if pad_t(sol): tail.append(f_round(f_rect(*pad_rect(sol)), PAD["r"]))        # the block the solenoid's rod pushes on
    # hub, tail, pad and the root of the tip blended into one outline; the tip itself (contact faces) stays sharp as drawn
    root = f_poly(tip).common(f_poly([pawl_pt(-9, -6), pawl_pt(9, -6), pawl_pt(9, 6), pawl_pt(-9, 6)]))
    s = lift(f_union(blend([f_circ(4.2, *Q)] + tail + [root], 1.0) + [f_poly(tip)]), z0, z1)
    s = s.cut(cyl(L["bore"] / 2, z0 - 1, z1 + 1, *Q))
    s = s.cut(cyl(1.0, z0 - 1, z1 + 1, Q[0], TAIL_Y - 2.2))                               # hole for a manual pull string
    a = math.radians(TS["leg_move"])
    s = s.cut(cyl(0.45, z0 - 1, z1 + 1, Q[0] + TS["r_move"] * math.cos(a), Q[1] + TS["r_move"] * math.sin(a)))   # torsion spring leg
    return s.removeSplitter()

def pawl_pad(sol=DEFAULT_SOL):
    """the pad on its own, to glue onto a pawl printed before the pad existed; new pawls have it already. The foot
    round the end of the tail holds it square while the glue sets and takes any slide, so the glue line is only
    pressed, never sheared. Its inside corner is relieved by a hole, so the block seats on the tail's flat faces and
    not on the round corner between them."""
    x0, x1, y0, y1 = pad_rect(sol)
    x2, yl = Q[0] + TAIL_W / 2, y0 - PAD["lip"]
    z0, z1 = ZM - L["pawl_t"] / 2, ZM + L["pawl_t"] / 2
    f = f_union([f_round(f_rect(x0, x1, y0, y1), PAD["r"]), f_rect(x0, x2, yl, y0)])          # the pad, and the foot under it
    return lift(f, z0, z1).cut(cyl(PAD["rel"], z0 - 1, z1 + 1, x1, y0)).removeSplitter()

def fork_plunger_y(theta):
    """centre of the fork plunger's round nose, touching the fork's flat underside (flat at H_FLAT, plunger line x = FP x)"""
    t = theta * D2R
    return (FP["x"] * math.sin(t) - H_FLAT - NOSE_R) / math.cos(t)

def fork_lever(theta):
    """lever of the plunger's push about the fork pivot, mm (no friction)"""
    t = theta * D2R
    return (FP["x"] - (H_FLAT + NOSE_R) * math.sin(t)) / math.cos(t)

PL_Z0 = ZM - CH / 2 + 0.05                                      # the plunger slides on the channel floor
PL_Z1 = Z1 - PL["gap"]                                          # and stays just under the lid, so it cannot tip
def fork_plunger(theta=0.0):
    """printed plunger in its place: a bar with a round nose (round in the plane of the latch, so it prints true lying flat)
    and a tail over the spring. The edges next to the lid are chamfered: they are the first layer when it is printed."""
    yf, r = fork_plunger_y(theta), NOSE_R
    ys = yf + r - PL["length"]                                  # spring face
    s = box(FP["x"] - r, FP["x"] + r, ys, yf, PL_Z0, PL_Z1).fuse([cyl(r, PL_Z0, PL_Z1, FP["x"], yf),
        box(FP["x"] - r, FP["x"] + r, ys - PL["tail"], ys + 1, ZM + PL["over"], PL_Z1)]).removeSplitter()
    return s.makeChamfer(PL["ch"], [e for e in s.Edges if e.BoundBox.ZMin > PL_Z1 - 1e-4])

def fork_plunger_print():
    """the same part upside down, as it is printed: the side next to the lid on the bed, so the tail needs no support"""
    s = fork_plunger(0); s.rotate(V(FP["x"], 0, ZM), V(0, 1, 0), 180); return s

def plunger_guide(theta=0.0):
    """how much of the plunger is inside the channel, mm"""
    return FP["mouth"] - (fork_plunger_y(theta) + NOSE_R - PL["length"] - PL["tail"])

def plungers(theta=0.0, phi=0.0):
    """plunger and springs in a given pose: name -> shape"""
    f = SPRINGS["fork"]
    out = dict(fork_plunger=fork_plunger(theta))
    w = f["wire"]                                               # end coils rest on the seat and on the plunger, not in them
    out["fork_spring"] = spring((FP["x"], FP["seat"] + w / 2 + 0.01, ZM), (0, 1, 0), spring_len(theta) - w - 0.02, f["od"], w)
    out["pawl_spring"] = torsion_spring(phi)
    return out

TS_Z1 = ZM - L["pawl_t"] / 2 - 0.05                             # top of the coil, just under the pawl
TS_Z0 = TS_Z1 - (TS["coils"] * 1.1 + 1) * TS["wire"]              # room for the coil plus 10 %, so the turns never touch in the CAD
def ts_post():
    """post the fixed leg rests against: its side touches the leg, on the leg's counter-clockwise side"""
    a = math.radians(TS["leg_fix"] + math.degrees(math.asin((TS["post_r"] + TS["wire"] / 2 + 0.02) / TS["r_post"])))
    return (Q[0] + TS["r_post"] * math.cos(a), Q[1] + TS["r_post"] * math.sin(a))

def torsion_spring(phi=0.0):
    """one wire: the fixed leg along the floor to the post, a right-hand coil round the pawl pin rising counter-clockwise
    from the fixed leg to the moving leg (so a counter-clockwise pawl swing winds it up), the moving leg out to the
    pawl's hole and 2 mm up into it. The legs are radial, bent out where they leave the coil."""
    w = TS["wire"]; rc = TS["coil_id"] / 2 + w / 2
    a0, a1 = TS["leg_fix"], TS["leg_move"] + phi
    frac = ((a1 - a0) % 360) / 360
    turns = round(TS["coils"] - frac) + frac                    # coil ends exactly where the legs start
    z0, z1 = TS_Z0 + w / 2, TS_Z1 - w / 2
    h = Part.makeHelix((z1 - z0) / turns, z1 - z0, rc)
    prof = Part.Wire(Part.makeCircle(w / 2, V(rc, 0, 0), V(0, 1, 0)))
    coil = Part.Wire(h).makePipeShell([prof], True, True)
    coil.rotate(V(0, 0, 0), V(0, 0, 1), a0); coil.translate(V(Q[0], Q[1], z0))
    def leg(ang, r, z, up):
        a = math.radians(ang); d = V(math.cos(a), math.sin(a), 0)
        p0 = V(Q[0], Q[1], z) + d * rc; p1 = p0 + d * (r - rc)
        s = Part.makeCylinder(w / 2, r - rc, p0, d).fuse(Part.makeSphere(w * 0.53, p0))   # round bend where it leaves the coil
        if up: s = s.fuse([Part.makeSphere(w * 0.53, p1), Part.makeCylinder(w / 2, 2.0, p1, V(0, 0, 1))])
        return s
    return coil.fuse([leg(a1, TS["r_move"], z1, True), leg(a0, TS["r_post"] + 1.5, z0, False)]).removeSplitter()

def torsion_torque(phi=0.0):
    """clockwise torque on the pawl, N mm"""
    d = TS["wire"]; D = TS["coil_id"] + d
    k = 200e3 * d ** 4 / (64 * D * TS["coils"])
    wind = TS["free_angle"] - (TS["leg_fix"] - TS["leg_move"]) + phi
    return k * math.radians(wind), k

def moving(theta=0.0, phi=0.0, sol=DEFAULT_SOL):
    """fork opened by theta, pawl tipped by phi (both counter-clockwise, deg), with the plungers following"""
    out = dict(fork=rot(fork(), theta), bearing=rot(bearing(), theta), bearing_pin=rot(pin((-B, 0, ZF), (0, 0, 1), L["fork_t"]), theta),
               pawl=rot(pawl(sol), phi, Q))
    out.update(plungers(theta, phi))
    return out

def spring_len(theta=0.0):
    return fork_plunger_y(theta) + NOSE_R - PL["length"] - FP["seat"]


# ------------------------------------------------------------------ fixed parts
def housing(sol):
    """the walls round the solenoid: inside +-hin from the back stops' faces (x0 - 0.3) to the front wall (xi1),
    outside +-hout from the plate's back edge (xb) to xf; back stop gap g (the spring's notch), front wall slot radius"""
    k = SOLENOIDS[sol]; b = SOL_BOX
    x0 = sol_x0(sol); x1 = x0 + k["l"]; hin = k["h"] / 2 + 0.25
    return dict(x0=x0, x1=x1, hin=hin, hout=hin + b["wall"], xb=x0 - 3.0, xi1=x1 + 0.3, xf=x1 + 0.3 + b["wall"],
                g=max(k["back_r"], k["spring_r"]) + 0.6, slot_r=k["rod_d"] / 2 + 1.3, xm=x0 + k["l"] / 2)

def wire_slot(sol, z0, z1, grow=0.0):
    """slot through the floor under the solenoid's push end: the leads come out of the frame there (turned towards the
    back plate) and go straight through the back plate and the rib or bulkhead behind it"""
    hs = housing(sol); r = 2.5 + grow; a, b = hs["x1"] - 7.3, hs["x1"] - 2.3
    return box(a, b, TAIL_Y - r, TAIL_Y + r, z0, z1).fuse([cyl(r, z0, z1, a, TAIL_Y), cyl(r, z0, z1, b, TAIL_Y)])

def wire_point(sol):
    hs = housing(sol); return (hs["x1"] - 4.8, TAIL_Y)

def outline(sol):
    """outer profile of back plate and lid; the solenoid box's outer walls are flush with it"""
    hs = housing(sol)
    yb, yt = TAIL_Y - hs["hout"], TAIL_Y + hs["hout"]
    return [(25.0, 16.8), (-17.5, 16.8), (-33.0, 11.5), (-37.5, 4.0), (-41.5, -21.5), (-42.5, yt), (hs["xb"], yt), (hs["xb"], yb),
            (6.0, yb), (13.5, -36.0), (20.0, -27.0), (25.0, -18.0)]

def plate_face(sol):
    return section(round_prism(outline(sol), 1.5, 0, Z0), Z0 / 2)

def rim(pts, w):
    """wall of width w along the outline through pts (outline order, so the inside is on the left)"""
    out = [f_circ(w, x, y) for x, y in pts[1:-1]]
    for (ax, ay), (bx, by) in zip(pts, pts[1:]):
        d = math.hypot(bx - ax, by - ay); nx, ny = -(by - ay) / d * w, (bx - ax) / d * w
        out.append(f_poly([(ax, ay), (bx, by), (bx + nx, by + ny), (ax + nx, ay + ny)]))
    return out

def sol_x0(sol):
    """left end of the solenoid body (rod points to +x and stops gap mm short of the BARE pawl tail; the pad on the
    tail stands in that gap, so the rod meets it earlier and neither the solenoid nor the body moves for the pad)"""
    k = SOLENOIDS[sol]
    return Q[0] - TAIL_W / 2 - k["gap"] - k["rod"] - k["l"]

def rod_gap(sol=DEFAULT_SOL):
    """clearance from the push tip at rest to the face it pushes on, mm: the gap to the bare tail less the pad"""
    return SOLENOIDS[sol]["gap"] - pad_t(sol)

def rod_travel(phi, sol=DEFAULT_SOL):
    """how far the push tip must move past the pad's rest face to turn the pawl phi deg (it slides on the tilted face)"""
    p = math.radians(phi); d = L["d"]; w = TAIL_W / 2 + pad_t(sol)
    return w * (1 - math.cos(p)) + (d - w * math.sin(p)) * math.tan(p)

def rod_phi(travel, sol=DEFAULT_SOL):
    """pawl angle, deg, after the push tip has moved travel mm past the pad's rest face"""
    lo, hi = 0.0, 60.0
    for _ in range(40):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if rod_travel(mid, sol) < travel else (lo, mid)
    return lo

def rod_contact(phi, sol=DEFAULT_SOL):
    """how far from the pivot, along the tail, the push tip touches when the pawl stands at phi deg. The pad reaches
    from d - 4 to d + 4 (PAD['h'] tall, flush with the tail's end), so the touch must stay inside that."""
    p = math.radians(phi); w = TAIL_W / 2 + pad_t(sol)
    return (L["d"] - w * math.sin(p)) / math.cos(p)

def mouth(z0, z1):
    g = L["slot"] / 2
    return [box(A - g, A + g, -1.1, 30, z0, z1), cyl(g, z0, z1, A, -1.1),
            prism([(A - g, 9.0), (A - g - 5.5, 17.5), (A + g + 5.5, 17.5), (A + g, 9.0)], z0, z1)]

def window(z0, z1):
    """the round window through a plate from z0 to z1, with a 45 deg chamfer on both edges"""
    r, c, x, y = WIN["d"] / 2, WIN["ch"], WIN["x"], WIN["y"]
    return [cyl(r, z0 - 1, z1 + 1, x, y), Part.makeCone(r + c + 1, r, c + 1, V(x, y, z0 - 1)),
            Part.makeCone(r, r + c + 0.01, c + 0.01, V(x, y, z1 - c))]

def channel(x0, y0, y1):
    """U channel for a plunger along y: outline of walls + floor, and the free space. The lid closes the top."""
    w = CH / 2; zf = ZM - w
    return f_rect(x0 - w - WALL, x0 + w + WALL, y0 - WALL, y1), box(x0 - w, x0 + w, y0, y1 + 1, zf, Z1 + 1)

def floor_z(sol):
    """top of the floor under the solenoid: a pocket in the back plate holds it on the mid plane"""
    fl = ZM - SOLENOIDS[sol]["t"] / 2 - 0.15
    return min(Z0, fl) if fl >= 1.2 else -1.0                                # too thick: window right through

def body(sol="mini"):
    hs = housing(sol)
    x0, x1, hin, g = hs["x0"], hs["x1"], hs["hin"], hs["g"]
    yb, yt = TAIL_Y - hs["hout"], TAIL_Y + hs["hout"]
    plate = round_prism(outline(sol), 1.5, 0, Z0)
    fb, fh = channel(FP["x"], FP["seat"], FP["mouth"])
    # every wall seen from above, merged into one outline with round inside corners, then cut to the plate's edge
    walls = [f_circ(R_POST, x, y) for x, y, _ in POSTS]
    walls += [f_rect(-37.5, Q[0] - TAIL_W / 2 - 0.05, -26.8, -24.0),         # rest stop for the pawl tail, joined to the left mount post
              fb,                                                            # fork plunger channel
              f_rect(-14.5, -2.0, -30.5, -26.25),                            # stop for the open fork: the nose lands on its top face
              f_rect(hs["xb"] - 1, hs["xf"], yb - 1, yt + 1)]                # round the solenoid (its inside is cut below)
    # rims along the edge: stiffen the plate and keep fingers and dust out; the bottom stays open so that dirt can fall out
    walls += rim([(25.0, -18.0), (25.0, 16.8)], 1.6) + rim([(-17.5, 16.8), (-33.0, 11.5), (-37.5, 4.0), (-41.5, -21.5), (-42.5, yt)], 1.6)
    pf = section(plate, Z0 / 2)
    s = plate.fuse(lift([a for f in blend(walls, FILLET) for a in f.common(pf).Faces], 0, Z1))
    # post for the torsion spring's fixed leg, lower than the pawl
    s = s.fuse(cyl(TS["post_r"], 0, TS_Z0 + 0.9, *ts_post()))
    cut = mouth(-1, 30) + [fh]
    cut += [cyl(L["press"] / 2, 0.6, 30, 0, 0), cyl(L["press"] / 2, 0.6, 30, *Q)]                # blind press-fit seats for the pivots
    cut += [cyl(1.6, -1, 30, x, y) if kind == "mount" else cyl(1.35, 1.2, 30, x, y) for x, y, kind in POSTS]
    # the solenoid's place between its walls, down to a pocket in the plate that holds it on the mid plane; open on top
    cut.append(box(x0 - 0.3, hs["xi1"], TAIL_Y - hin, TAIL_Y + hin, floor_z(sol), Z1 + 1))
    # round notch for the return spring and back end; the back stops are what stays at the frame's four corners
    cut += [Part.makeCylinder(g, x0 + 0.01 - hs["xb"] + 1, V(hs["xb"] - 1, TAIL_Y, ZM), V(1, 0, 0)),
            box(hs["xb"] - 1, x0 + 0.01, TAIL_Y - min(g, 5.0), TAIL_Y + min(g, 5.0), -1, ZM)]      # no thin skin under it
    # front wall: a slot for the push rod with its rubber ring and nut, open at the top (under the lid)
    r = hs["slot_r"]
    cut += [Part.makeCylinder(r, hs["xf"] - hs["xi1"] + 0.2, V(hs["xi1"] - 0.1, TAIL_Y, ZM), V(1, 0, 0)),
            box(hs["xi1"] - 0.1, hs["xf"] + 0.1, TAIL_Y - r, TAIL_Y + r, ZM, Z1 + 1)]
    cut.append(wire_slot(sol, -1, floor_z(sol) + 0.2))
    cut += window(0, Z0)
    return s.cut(cut).removeSplitter()

def lid(sol="mini", t=None):
    hs = housing(sol); t = t or L["lid"]
    x0, hin, g = hs["x0"], hs["hin"], hs["g"]
    s = round_prism(outline(sol), 1.5, Z1, Z1 + t)
    a, b = Z1 - 1, Z1 + t + 1
    cut = mouth(a, b)
    cut += [cyl(1.55, a, b, 0, 0), cyl(1.55, a, b, *Q)]
    cut += [cyl(1.6, a, b, x, y) for x, y, _ in POSTS]
    cut += [box(hs["x1"] - SOL_BOX["window"], hs["xi1"], TAIL_Y - hin, TAIL_Y + hin, a, b),    # short window over the push end: leads
            box(hs["xb"] - 40, x0 + 0.01, TAIL_Y - g, TAIL_Y + g, a, b)]                     # the return spring's notch
    return s.cut(cut).removeSplitter()

def spacer(lower=False, fork=False):
    """pawl spacers put the thin pawl in the middle layer; the lower one is shorter, the torsion coil sits on it.
    fork=True: the ring over the fork's top washer, up to the lid (the lid sits higher than the mechanism needs)"""
    if fork:
        hgt = Z1 - (ZF + L["fork_t"] + L["washer"]) - 0.05
        return cyl(3.0, 0, hgt).cut(cyl(L["bore"] / 2, -1, hgt + 1))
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
    if k["spring_len"]:
        sol_s = sol_s.fuse(Part.makeCylinder(k["spring_r"], k["spring_len"], V(x0 - k["spring_len"], TAIL_Y, ZM), X))
    pins = Part.makeCompound([pin((0, 0, 0.6), (0, 0, 1), PIVOT_LEN), pin((Q[0], Q[1], 0.6), (0, 0, 1), PIVOT_LEN)])
    wash = Part.makeCompound([cyl(3.4, z, z + L["washer"], *p).cut(cyl(1.6, z - 1, z + 1, *p))
                              for p, zs in (((0, 0), (ZF - L["washer"], ZF + L["fork_t"])),
                                            (Q, (Z0, Z1 - L["washer"]))) for z in zs])
    lo, up, fs = spacer(True), spacer(False), spacer(fork=True)
    spac = Part.makeCompound([lo.translated(V(Q[0], Q[1], Z0 + L["washer"])), up.translated(V(Q[0], Q[1], Z1 - L["washer"] - up.BoundBox.ZLength)),
                              fs.translated(V(0, 0, ZF + L["fork_t"] + L["washer"]))])
    bolts = []
    for x, y, kind in POSTS:
        if kind == "mount":
            bolts.append(cyl(1.5, -rib_t - 2.6, ZT, x, y).fuse([cyl(2.75, ZT, ZT + 1.8, x, y), cyl(3.0, -rib_t - 2.4, -rib_t, x, y)]))
        else:
            bolts.append(cyl(1.5, 2.2, ZT, x, y).fuse(cyl(2.75, ZT, ZT + 1.8, x, y)))
    return dict(Solenoid=(sol_s, k["mass"]), Pivots=(pins, 1.6), Washers=(wash, 0.5), Spacers=(spac, 0.1),
                Bolts=(Part.makeCompound(bolts), 5.5))

PIVOT_LEN = round(ZT - 0.6)                                   # 3 mm dowel, pressed into the back plate, ends flush with the lid
BEARING_PIN_LEN = round(L["fork_t"] - 0.1, 1)                 # 9.6: flush with the fork, never longer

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

# ------------------------------------------------------------------ detailed solenoid (third-party model, if present)
STEP_NAMES = dict(Cievka="coil", Drziak1="frame", Drziak2="frame back plate", Jadro="coil core", Matica="cap nut",
                  Oska="plunger shaft", Pruzina_oa_0="return spring", Segerka="circlip", Tesnenie="seal")
STEP_MOVING = ("Matica", "Oska", "Segerka", "Tesnenie")
def solenoid_step(sol="jf0530", stroke=0.0):
    """the JF-0530B from a third-party STEP (Solid Edge model, not in this repo, push end on -x, frame face at x = -18.43), placed
    like the solenoid in hardware(): push end towards the pawl, leads on the lid side. stroke: how far the plunger has
    moved towards the pawl. Returns {part name: shape}, or {} without the file. The spring is not shortened; the model's
    straight leads (they run 15 mm forward along the rod) are left out: real ones are bent up out of the lid's window."""
    import os
    here = os.path.dirname(os.path.abspath(__file__))
    paths = [os.path.join(here, "grabcad", "JF-0530B.stp"),            # third-party models: kept out of this public repo
             os.path.join(here, "..", "dev-docs", "design", "cad", "payload-rig", "solenoid-models", "JF-0530B_solid-edge.stp")]
    path = next((p for p in paths if os.path.exists(p)), None)
    if sol != "jf0530" or not path: return {}
    import FreeCAD as App, Import
    doc = App.newDocument("jf0530b_step", hidden=True) if "hidden" in App.newDocument.__doc__ else App.newDocument("jf0530b_step")
    Import.insert(path, doc.Name)
    out = {}
    x1 = sol_x0(sol) + SOLENOIDS[sol]["l"]
    for o in doc.Objects:
        if o.TypeId != "Part::Feature" or not o.Shape.Solids or o.Label not in STEP_NAMES: continue
        s = o.Shape.copy()
        s.rotate(V(0, 0, 0), V(0, 0, 1), 180)
        s.rotate(V(0, 0, 0), V(1, 0, 0), 90)
        s.translate(V(x1 - 18.43 + (stroke if o.Label in STEP_MOVING else 0.0), TAIL_Y, ZM))
        if o.Label == "Cievka":                                # the coil without its leads
            s = s.common(box(x1 - SOLENOIDS[sol]["l"], x1, TAIL_Y - 7.75, TAIL_Y + 7.75, ZM - 6.5, ZM + 6.5))
        out[o.Label] = s
    App.closeDocument(doc.Name)
    return out
