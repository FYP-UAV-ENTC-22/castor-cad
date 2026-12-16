# CASTOR drone-side cable mount v0.1, SUPERSEDED by ../drone_mount.py (v0.2, on the landing gear legs).
# Kept as the fallback if the leg mount does not bench out: it clamps the battery rails instead, 124 g.
#
# v0.1: two printed yokes clamped to the battery rails, one spine under the stock
# battery holder, and a ladder of holes hanging from the middle of it.
#   freecadcmd drone_mount.py      geometry, clash check against the airframe, mass report, print/*.stl
#   freecad drone_mount.py         the same plus colours and .FCStd; MOUNT_SHOTS=1 also writes pictures
#
# No release mechanism at this end (Kiran, 2026-12-15): the cable's D-ring drops into the ladder's front channel and an
# M3 bolt through the chosen hole crosses the channel and captures it, so the bolt carries the ring in double shear.
#
# Three printed parts only: the yoke (printed twice, the aft one is the same part turned 180 degrees about z), the cap
# (four times) and the spine, which carries the ladder. Everything else is M3 hardware.
#
# Frame: x along the rails (fore and aft), y across them, z up, z = 0 at the rail axis, so every number below is a
# depth under the rails. Units mm. The drone body frame is airframe.BODY_Z above z = 0.
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
UP = os.path.dirname(HERE)            # drone_mount/, where airframe.py lives
ROOT = os.path.dirname(UP)
sys.path[:0] = [HERE, UP, ROOT]
import importlib
import FreeCAD as App
import Part
from FreeCAD import Vector as V
import airframe as AIR
importlib.reload(AIR)
from airframe import AF, BODY_Z, GROUND
from lib.shapes import box, cyl, prism
from lib.doc import fit_window, new_doc, write_view_data
from lib.export import print_stl
from lib.mass import body_inertia, combine, mass_cg, si

OUT = os.environ.get("MOUNT_OUT", HERE)

P = dict(
    # ---- the clamp at each end of the rails
    end_margin=6.0,          # rail left free beyond the clamp at each end
    clamp_x=24.0,            # clamp length along the rails
    clamp_y=84.0,            # clamp width: over both rails, with room for the bolts outboard of them
    clamp_z=10.0,            # how far the clamp reaches below the rail axis (4.7 of it under the groove)
    cap_wall=2.8,            # the cap is a saddle of this wall over the rail, not a block: 8.1 tall at the crown
    cap_pad=4.0, cap_w=19.0, # the flat its bolts pull on, and the cap's width along y
    bolt_off=8.0,            # cap bolts this far either side of a rail's axis
    fit=0.30,                # added to the rail's radius in the groove, so a printed saddle still seats
    # ---- the leg from the clamp down to the spine. Its inner edge has to miss the battery, which overhangs the
    # stock holder by a long way (135 long, so x = +-67.5, from 31.5 below the rails upwards), and leave room beside
    # it for the battery leads, so the arm is a 20 mm bar set towards the outer end of the clamp.
    leg_t=8.0,               # leg and spine thickness across the rails
    arm_w=20.0,              # the angled arm's width along the rails, where it leaves the clamp
    arm_in=78.0,             # where the arm's inner edge lands on the lap pad
    # ---- the spine, which crosses under the stock holder on the centre line
    spine_top=41.0, spine_bottom=59.0,      # its band below the rails; the holder reaches 35.5 down
    spine_x=100.0,           # each end of the spine
    lap_in=70.0,             # the half lap with a leg runs from here to spine_x
    joint_bolts=(76.0, 94.0),               # |x| of the two M3 through one lap
    # ---- the ladder. The blade is wide enough, and its channel deep enough, that the whole D-ring hangs inside the
    # channel on the bolt: 20 mm ring, so 8.5 mm from the bolt to its back, and the channel is floored 10 mm behind it.
    # The bolt holes are on x = 0, the drone's centre line, so the cable hangs from the centre whichever hole is used.
    lad_front=12.0, lad_back=18.0, lad_t=12.0,   # blade front and back faces either side of the bolt line, thickness
    slot=4.2, slot_back=10.0,                    # the channel: 4.2 wide across y, open at the front, floored at +10
    hole=3.2,                # M3 running fit: the cable bolt, the lap bolts and the cap bolts
    hole_top=65.0, hole_pitch=10.0, holes=9,  # first hole as close under the spine as the ring's channel allows
    tip=5.0,                 # material below the last hole
    # ---- fasteners and material
    m3_head=5.6, m3_nut=5.6, m3_nut_t=2.5,
    abs_rho=1.05e-3 * 0.9,   # g/mm3, as the rig's parts are costed: solid ABS at 90 %, so an upper bound on a print
)
R_RAIL = AF["rail_d"] / 2
CAP_T = R_RAIL + P["fit"] + P["cap_wall"]              # how tall the cap stands over the rail axis
Y_RAIL = AF["rail_cl"] / 2
NUT_R = P["m3_nut"] / 2 / math.cos(math.radians(30))
YOKE_X = AF["rail_len"] / 2 - P["end_margin"] - P["clamp_x"] / 2       # centre of a clamp along the rails
X0, X1 = YOKE_X - P["clamp_x"] / 2, YOKE_X + P["clamp_x"] / 2
Z_JOINT = -(P["spine_top"] + P["spine_bottom"]) / 2                    # the lap bolts' line
Z_LAST = P["hole_top"] + (P["holes"] - 1) * P["hole_pitch"]
Z_TIP = Z_LAST + P["tip"]
HOLDER_LOW = AF["tray_top"] + AF["tray_t"] + AF["strap_t"]             # lowest part of the stock holder, 35.5


def xz_prism(pts, y0, y1):
    """A profile drawn in the x-z plane as (x, z), extruded across y. Nearly all of this part is drawn that way: it is
    a flat structure in the plane through the drone's centre line and the rails."""
    w = Part.makePolygon([V(px, y0, pz) for px, pz in pts] + [V(pts[0][0], y0, pts[0][1])])
    return Part.Face(w).extrude(V(0, y1 - y0, 0))


def turned(s):
    """The same part rotated 180 degrees about z: the aft yoke is the fore yoke turned round, and that swaps which
    side of the lap it keeps, which is exactly what the spine's two ends want."""
    c = s.copy()
    c.rotate(V(0, 0, 0), V(0, 0, 1), 180)
    return c


LOG = []
def say(*a):
    line = " ".join(str(x) for x in a)
    LOG.append(line); print(line, flush=True)


PARTS = []       # name, shape, colour, group, mass in g or density in g/mm3
def add(name, shape, colour, group, mat):
    PARTS.append((name, shape, colour, group, mat)); return shape


C = dict(abs=(0.20, 0.45, 0.70), abs2=(0.16, 0.36, 0.58), steel=(0.62, 0.64, 0.67), ring=(0.75, 0.70, 0.35),
         rope=(0.90, 0.80, 0.55))


def hexagon(x, y, r):
    return [(x + r * math.cos(math.radians(60 * i)), y + r * math.sin(math.radians(60 * i))) for i in range(6)]


def groove(x0, x1, y, r):
    """The half round a rail sits in, cut from a block."""
    return Part.makeCylinder(r, x1 - x0, V(x0, y, 0), V(1, 0, 0))


# ------------------------------------------------------------------ the yoke: clamp half plus the leg
def yoke():
    """One printed part: the lower half of the clamp over both rails, and the leg down to the spine, ending in a half
    lap. Printed on its side (the x-z plane on the bed), so the layers run along the leg's load path and the rail
    grooves need no support."""
    t = P["leg_t"]
    s = box(X0, X1, -P["clamp_y"] / 2, P["clamp_y"] / 2, -P["clamp_z"], 0.0)
    for sy in (1, -1):
        s = s.cut(groove(X0 - 1, X1 + 1, sy * Y_RAIL, R_RAIL + P["fit"]))
    for sy in (1, -1):                              # cap bolts, pulling against nuts let into the underside
        for d in (-P["bolt_off"], P["bolt_off"]):
            y = sy * Y_RAIL + d
            s = s.cut(cyl(P["hole"] / 2, -P["clamp_z"] - 1, 1.0, YOKE_X, y))
            s = s.cut(prism(hexagon(YOKE_X, y, NUT_R), -P["clamp_z"] - 0.1, -P["clamp_z"] + P["m3_nut_t"]))
    # the leg: an angled arm from the clamp down to the lap pad beside the spine's end. The arm is narrower than the
    # clamp and sits towards its outer end, which keeps it off the battery and leaves the leads a way past.
    leg = xz_prism([(X1 - P["arm_w"], 0.0), (X1, 0.0), (P["spine_x"], -P["spine_top"]), (P["spine_x"], -P["spine_bottom"]),
                    (P["lap_in"], -P["spine_bottom"]), (P["lap_in"], -P["spine_top"]), (P["arm_in"], -P["spine_top"])],
                   -t / 2, t / 2)
    s = s.fuse(leg).removeSplitter()
    s = s.cut(box(P["lap_in"] - 1, P["spine_x"] + 1, 0.0, t, -P["spine_bottom"] - 1, -P["spine_top"]))   # half the lap
    for bx in P["joint_bolts"]:
        s = s.cut(Part.makeCylinder(P["hole"] / 2, t + 2, V(bx, -t / 2 - 1, Z_JOINT), V(0, 1, 0)))
    return s.removeSplitter()        # left square on purpose: an OCC fillet here comes back with a nonsense bound box


def cap(sign_x=1, sign_y=1):
    """One rail's cap: the other half of the groove. A saddle rather than a block, so it is a constant wall over the
    rail with a flat pad at each bolt, which takes the bulk and most of the weight out of it."""
    x, y = sign_x * YOKE_X, sign_y * Y_RAIL
    x0, x1 = x - P["clamp_x"] / 2, x + P["clamp_x"] / 2
    y0, y1 = y - P["cap_w"] / 2, y + P["cap_w"] / 2
    s = box(x0, x1, y0, y1, 0.0, P["cap_pad"])                                   # the pads the bolt heads pull on
    dome = Part.makeCylinder(CAP_T, P["clamp_x"], V(x0, y, 0), V(1, 0, 0))       # the wall over the rail
    s = s.fuse(dome.common(box(x0, x1, y0, y1, 0.0, CAP_T + 1)))
    s = s.cut(groove(x0 - 1, x1 + 1, y, R_RAIL + P["fit"]))
    for d in (-P["bolt_off"], P["bolt_off"]):
        s = s.cut(cyl(P["hole"] / 2, -1.0, CAP_T + 1, x, y + d))
    return s.removeSplitter()


# ------------------------------------------------------------------ the spine and its ladder, one printed part
def spine():
    """The spine crosses under the stock holder and the ladder hangs from its middle. The ladder is a blade with a
    channel down its front face: the D-ring's wire drops into the channel and the bolt through the chosen hole crosses
    it, so the ring cannot come off while the bolt is in. Printed flat, layers across y."""
    t, bt = P["leg_t"], P["lad_t"]
    xf, xb = -P["lad_front"], P["lad_back"]
    s = xz_prism([(-P["spine_x"], -P["spine_bottom"]), (P["spine_x"], -P["spine_bottom"]),
                  (P["spine_x"], -P["spine_top"]), (-P["spine_x"], -P["spine_top"])], -t / 2, t / 2)
    # the two half laps, on opposite faces, so one yoke print serves both ends
    s = s.cut(box(P["lap_in"] - 1, P["spine_x"] + 1, -t, 0.0, -P["spine_bottom"] - 1, -P["spine_top"] + 1))
    s = s.cut(box(-P["spine_x"] - 1, -P["lap_in"] + 1, 0.0, t, -P["spine_bottom"] - 1, -P["spine_top"] + 1))
    # the blade, with its corners taken off at the tip
    ch = 4.0
    s = s.fuse(xz_prism([(xf, -Z_TIP + ch), (xf + ch, -Z_TIP), (xb - ch, -Z_TIP), (xb, -Z_TIP + ch),
                         (xb, -P["spine_top"]), (xf, -P["spine_top"])], -bt / 2, bt / 2)).removeSplitter()
    # the channel the ring hangs in, open towards the front (-x) and at the tip, starting just below the spine
    s = s.cut(box(xf - 1, P["slot_back"], -P["slot"] / 2, P["slot"] / 2, -Z_TIP - 1, -P["spine_bottom"] - 2))
    for i in range(P["holes"]):                     # the anchor holes, on the centre line
        z = -(P["hole_top"] + i * P["hole_pitch"])
        s = s.cut(Part.makeCylinder(P["hole"] / 2, bt + 2, V(0, -bt / 2 - 1, z), V(0, 1, 0)))
    for bx in P["joint_bolts"]:                     # through both laps
        for sx in (1, -1):
            s = s.cut(Part.makeCylinder(P["hole"] / 2, t + 2, V(sx * bx, -t / 2 - 1, Z_JOINT), V(0, 1, 0)))
    return s


# ------------------------------------------------------------------ the fittings, drawn only to be looked at
def ring(z, d=20.0, wire=3.0):
    """A 20 mm D-ring on the bolt, the same fitting as the rig end, hanging in the x-z plane."""
    return Part.makeTorus((d - wire) / 2, wire / 2, V(0, 0, z - (d - wire) / 2), V(0, 1, 0))


def pin(z):
    """The cable bolt: an M3 through the chosen hole, nut on the far side."""
    t = P["lad_t"]
    b = Part.makeCylinder(1.5, t + 8, V(0, -t / 2 - 4, z), V(0, 1, 0))
    head = prism(hexagon(0, 0, P["m3_head"] / 2 / math.cos(math.radians(30))), 0, 2.4)
    head = head.copy(); head.rotate(V(0, 0, 0), V(1, 0, 0), -90); head.translate(V(0, -t / 2 - 4, z))
    nut = prism(hexagon(0, 0, NUT_R), 0, P["m3_nut_t"])
    nut = nut.copy(); nut.rotate(V(0, 0, 0), V(1, 0, 0), -90); nut.translate(V(0, t / 2 + 1.5, z))
    return b.fuse([head, nut])


def cable(z, length=60.0, deg=28.65):
    """Where the rope leaves, at about the angle the formation trains at, towards the rig (-x)."""
    d = V(-math.sin(math.radians(deg)), 0, -math.cos(math.radians(deg)))
    return Part.makeCylinder(1.0, length, V(0, 0, z - 17.0), d)


# ------------------------------------------------------------------ build
PIN_HOLE = int(os.environ.get("MOUNT_HOLE", (P["holes"] + 1) // 2))        # which hole the cable is drawn in
Z_PIN = -(P["hole_top"] + (PIN_HOLE - 1) * P["hole_pitch"])

YOKE = yoke()
add("Yoke_fwd", YOKE, C["abs"], "Mount", P["abs_rho"])
add("Yoke_aft", turned(YOKE), C["abs"], "Mount", P["abs_rho"])
for sign, tag in ((1, "fwd"), (-1, "aft")):
    for sy, side in ((1, "left"), (-1, "right")):
        add(f"Cap_{tag}_{side}", cap(sign, sy), C["abs2"], "Mount", P["abs_rho"])
        for d in (-P["bolt_off"], P["bolt_off"]):
            y = sy * Y_RAIL + d
            b = Part.makeCylinder(1.5, P["cap_pad"] + P["clamp_z"] + 2, V(sign * YOKE_X, y, P["cap_pad"] + 1), V(0, 0, -1))
            add(f"CapBolt_{tag}_{side}_{d:+.0f}", b, C["steel"], "Fasteners", 1.8)       # M3 x 16 with its nut
add("Spine", spine(), C["abs"], "Mount", P["abs_rho"])
for bx in P["joint_bolts"]:
    for sx in (1, -1):
        b = Part.makeCylinder(1.5, P["leg_t"] + 6, V(sx * bx, -P["leg_t"] / 2 - 3, Z_JOINT), V(0, 1, 0))
        add(f"LapBolt_{sx:+d}{bx:.0f}", b, C["steel"], "Fasteners", 1.8)                # M3 x 16 with its nut
add("Pin", pin(Z_PIN), C["steel"], "Fasteners", 1.8)
add("DRing", ring(Z_PIN), C["ring"], "Cable", 3.5)
add("Rope", cable(Z_PIN), C["rope"], "Cable", 1.0)

REF = AIR.reference_parts()

# ------------------------------------------------------------------ what it has to miss
def clashes(limit=0.5):
    """Mount against airframe, and the mount's own parts against each other, which is how the half laps get checked."""
    out = []
    mine = [(n, s) for n, s, _, g, _ in PARTS if g == "Mount"]
    hang = [(n, s) for n, s, _, g, _ in PARTS if g == "Cable"]          # the ring has to hang clear inside the channel
    for n, s in mine + hang:
        for m, t, _, g in REF:
            if not s.BoundBox.intersect(t.BoundBox): continue
            v = s.common(t).Volume
            if v > limit: out.append((n, m, round(v, 2)))
    for i, (n, s) in enumerate(mine):
        for m, t in mine[i + 1:] + hang:
            if not s.BoundBox.intersect(t.BoundBox): continue
            v = s.common(t).Volume
            if v > limit: out.append((n, m, round(v, 2)))
    return out


cl = clashes()
say(f"drone mount v0.1: clamps at x = +-{YOKE_X:.1f} on rails {AF['rail_cl']:.1f} apart and {AF['rail_len']:.0f} long, "
      f"spine {2 * P['spine_x']:.0f} long at {P['spine_top']:.0f} to {P['spine_bottom']:.0f} below them, "
      f"{P['holes']} anchor holes {P['hole_top']:.0f} to {Z_LAST:.0f} down")
say("clash check (mount vs airframe, and mount vs itself):", "nothing touches" if not cl else cl)
say(f"  stock holder reaches {HOLDER_LOW:.1f} below the rails, the spine starts at {P['spine_top']:.1f}: "
      f"{P['spine_top'] - HOLDER_LOW:+.1f} mm of clearance")
ARM_AT_BATT = P["arm_in"] + (P["spine_top"] - AF["tray_top"]) / P["spine_top"] * (X1 - P["arm_w"] - P["arm_in"])
say(f"  battery ends at x = +-{AF['batt'][0] / 2:.1f}; the arm's inner edge is at x = {ARM_AT_BATT:.1f} where the "
    f"battery bottoms out ({AF['tray_top']:.1f} down), so {ARM_AT_BATT - AF['batt'][0] / 2:.1f} mm beside it for the leads")
say(f"  ladder tip {Z_TIP:.1f} below the rails, ground at {GROUND:.1f}: {GROUND - Z_TIP:+.1f} mm of clearance")
say(f"  lowest hole {Z_LAST:.1f} below the rails, {GROUND - Z_LAST:.1f} above the ground")

# ------------------------------------------------------------------ mass, inertia and the anchor positions
rows = [(n, g, *mass_cg(s, m)) for n, s, _, g, m in PARTS]
groups = {}
for n, g, m, c in rows: groups[g] = groups.get(g, 0) + m
say("mass estimate (ABS 1.05 g/cm3 at 90 % fill, so an upper bound; steel from the drawn volume; nothing weighed)")
for g in sorted(groups): say(f"  {g:12s} {groups[g]:6.1f} g")
flying = [body_inertia(s, m) for n, s, _, g, m in PARTS if g in ("Mount", "Fasteners")]
M, c, I = combine(flying)
say(f"  {'per drone':12s} {M:6.1f} g  (mount and fasteners, no rope or ring)")
say(f"  centre of mass {c.x:+.1f} {c.y:+.1f} {c.z:+.1f} mm from the rail axis, so "
      f"{-(c.z - 0) + BODY_Z:.1f} mm below the body origin")
say(f"  inertia about it (g mm2): Ixx {I[0][0]:.0f}  Iyy {I[1][1]:.0f}  Izz {I[2][2]:.0f}")

anchors = []
for i in range(P["holes"]):
    depth = P["hole_top"] + i * P["hole_pitch"]
    anchors.append({"hole": i + 1, "depth_below_rails_mm": round(depth, 1),
                    "body_frame_z_m": round(-(depth + BODY_Z) * 1e-3, 4),
                    "above_ground_mm": round(GROUND - depth, 1)})
say("anchor holes (body frame z as s500.yaml measures it, and height above the ground):")
for a in anchors:
    say(f"  hole {a['hole']}: {a['depth_below_rails_mm']:5.1f} below the rails, body z {a['body_frame_z_m']:+.4f} m, "
          f"{a['above_ground_mm']:5.1f} mm above the ground")

# ------------------------------------------------------------------ files
pd = os.path.join(OUT, "print"); os.makedirs(pd, exist_ok=True)
for n, s in (("drone_mount_yoke", YOKE), ("drone_mount_cap", cap(1, 1)), ("drone_mount_spine", spine())):
    b = print_stl(os.path.join(pd, n + ".stl"), s)
    say(f"  print/{n}.stl  {b.XLength:.0f} x {b.YLength:.0f} x {b.ZLength:.1f} mm")

with open(os.path.join(OUT, "anchor_points.json"), "w") as fh:
    json.dump({"source": "castor-cad/drone_mount/v0_1/drone_mount.py",
               "frame": "drone body frame (middle of the arm plane), z up, metres",
               "rail_axis_below_body_origin_m": round(BODY_Z * 1e-3, 5),
               "ground_below_body_origin_m": round((GROUND - BODY_Z) * 1e-3, 5),
               "estimated": True, "holes": anchors,
               "mass": si(*combine(flying))}, fh, indent=2)
    fh.write("\n")

with open(os.path.join(OUT, "mass_report.txt"), "w") as fh:
    fh.write("\n".join(LOG) + "\n")
Part.makeCompound([s for _, s, _, g, _ in PARTS if g != "Cable"]).exportStep(
    os.path.join(OUT, "CASTOR_drone_mount.step"))

ALL_PARTS = PARTS + [(n, s, c, g, 0) for n, s, c, g in REF]


def transparency(name, group):
    """The airframe is only there to fit against, so it is see-through; the mount itself is solid."""
    return {"Airframe": 70, "Battery": 55, "LandingGear": 60, "StockHolder": 35}.get(group, 0)


doc = new_doc("CASTOR_drone_mount", ALL_PARTS, transparency)
mount_f = os.path.join(OUT, "CASTOR_drone_mount.FCStd")
doc.saveAs(mount_f)
if not App.GuiUp:      # freecadcmd saves no view data at all, so the window would open this grey with everything hidden
    write_view_data(mount_f, ALL_PARTS, transparency, "castor-cad/drone_mount/v0_1/drone_mount.py")
fit_window((("CASTOR_drone_mount", "viewIsometric"),))

if os.environ.get("MOUNT_SHOTS"):
    from lib import render; importlib.reload(render)
    ALL = PARTS + [(n, s, c, g, 0) for n, s, c, g in REF]
    def it(keep=lambda n, g: True):
        op = {"Airframe": 0.25, "Battery": 0.3, "LandingGear": 0.25, "StockHolder": 0.75}
        return [(s, c, op.get(g, 1.0)) for n, s, c, g, _ in ALL if keep(n, g) and s.Volume > 0]
    def out(n): return os.path.join(OUT, n + ".png")
    up = (0, 0, 1)
    render.picture(out("drone_mount_iso"), it(), (1, -1.15, 0.6), up, zoom=1.2)
    render.picture(out("drone_mount_side"), it(), (0, -1, 0), up, zoom=1.15)
    render.picture(out("drone_mount_front"), it(), (-1, 0, 0), up, zoom=1.15)
    render.picture(out("drone_mount_bare"), it(lambda n, g: g in ("Mount", "Fasteners", "Cable")), (0.9, -1, 0.45), up,
                   zoom=1.2)
    # the anchor, from the front and with the blade see-through, which is the only way the ring in its channel shows
    see = [(s, c, 0.35 if n == "Spine" else 1.0) for n, s, c, g, _ in ALL if g in ("Mount", "Fasteners", "Cable")]
    render.picture(out("drone_mount_anchor"), see, (-1, -0.75, 0.3), up, focus=(0, 0, Z_PIN + 6), scale=42)
