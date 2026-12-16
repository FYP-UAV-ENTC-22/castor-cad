# CASTOR drone-side cable mount v0.2: a cross-bar between the two landing gear legs.
#   freecadcmd drone_mount.py      geometry, clash check against the airframe, mass report, print/*.stl
#   freecad drone_mount.py         the same plus colours and .FCStd; MOUNT_SHOTS=1 also writes pictures
#   MOUNT_SET=n                    which of the settings to draw (default: the lowest, the one we fly)
#
# Kiran, 2026-12-15: hang the cable off the slanted landing gear legs, not the battery rails, to cut weight and
# complexity; holes rather than grooves; and no vertical adjustment in the middle pole, so the anchor is one fixed
# hole in a lug under the coupler and the only adjustment is how far each strap slides into it. v0.1, which clamped
# the battery rails, is kept in v0_1/ as the fallback.
#
# Three printed designs, five pieces: the strap (a collar half with the bar attached, printed twice, the second one
# the same part turned 180 degrees about the vertical through the leg plane), the collar cap (twice) and the coupler
# block with its anchor lug (once). Everything else is M3.
#
# Why the bar has to telescope: the legs splay, 87.0 mm apart where they leave the frame and 186.9 at the skid, so
# the gap between them grows 0.632 mm for every mm of depth. A fixed-length bar fits one height only.
#
# How a height is chosen: the lock bolt sits at the middle of the block, so a strap's pinned hole lands on the block's
# centre. With collar axes at +-YL, hole distances d_a and d_b from their collars and the block centre at y_b:
#     YL - d_a = y_b   and   -YL + d_b = y_b   =>   YL = (d_a + d_b) / 2,  y_b = (d_b - d_a) / 2
# so both straps on the same hole gives a setting on the centre line, and one strap moved by one hole gives the half
# step with the block 3 mm off it. The legs then say where the collars have to clamp.
#
# Frame: x along the rails (fore and aft), y across them, z up, z = 0 at the rail axis, so every number below is a
# depth under the rails. Units mm. The drone body frame is airframe.BODY_Z above z = 0.
import json, math, os, sys
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
ROOT = os.path.dirname(HERE)
sys.path[:0] = [HERE, ROOT]
import importlib
import FreeCAD as App
import Part
from FreeCAD import Vector as V
import airframe as AIR
importlib.reload(AIR)
from airframe import AF, BODY_Z, GROUND
from lib.shapes import box, cyl, prism, round_prism
from lib.doc import fit_window, new_doc, write_view_data
from lib.export import print_stl
from lib.mass import body_inertia, combine, mass_cg, si

OUT = os.environ.get("MOUNT_OUT", HERE)

P = dict(
    # ---- the collar: a split clamp round one 16 mm leg. The bore is drawn under size and the two halves start
    # `gap` apart, so tightening closes onto the tube instead of the halves meeting first. `collar_len` is not a
    # free number any more: it is derived below from how far up the tube the bar's root reaches.
    bore=15.8, collar_od=23.0, gap=1.2,
    flange_t=4.0, flange_thick=7.0, flange_out=10.0, bolt_out=16.5,   # the ears: thick where they meet the tube,
                                                     # thinner at the tips, so they blend into it instead of butting on
    # ---- the strap: a bar standing on edge, so its stiffness is in the plane it is bent in. It is deepest where the
    # moment is, at the coupler, and tapers to `root_h` at the collar, where the moment has run out; what grows
    # instead is its width, so the root is a gusset wrapped on the tube rather than a block butted onto it.
    strap_t=6.0, strap_h=20.0, root_h=14.0, strap_len=98.0,   # length measured from the collar axis
    fan_hold=7.0, fan_len=30.0,                      # full width until fan_hold from the leg axis, back to strap_t
                                                     # by fan_len; the width itself is derived from the collar
    strap_pitch=6.0, strap_holes=6,
    strap_gap=0.6,                                   # between the two straps inside the block
    # ---- the coupler block: a sleeve both straps slide through, one M3 through the lot. The sleeve carries 85 % of
    # the bending at mid-span with a 2.8 mm wall and is nowhere near its limit, so the wall is set by printing it.
    block_len=44.0, block_wall=2.8, slot_fit=0.3,
    # ---- the anchor lug under it: one hole, and a channel the D-ring hangs in so the pin holds it in double shear.
    # The lug is the block's own width in x and tapers out of its underside, so the two read as one body.
    lug_drop=22.0,                                   # anchor hole below the strap centre line
    lug_below=6.0, lug_tip_y=11.0, lug_taper=9.0, lug_slot=4.2, lug_slot_top=3.0,
    edge_r=2.0, flange_r=1.5,                        # the corners taken off every profile
    hole=3.2, m3_head=5.6, m3_nut=5.6, m3_nut_t=2.5,
    ring_d=20.0, ring_wire=3.0,
    # ---- what the part has to stay clear of
    clear_ground=7.0,        # printed tip above the foam line at the lowest setting
    clear_holder=4.0,        # block top below the stock battery holder
    clear_skid=4.0,          # collar's lower end off the skid tube
    abs_rho=1.05e-3 * 0.9,   # g/mm3: solid ABS at 90 %, so an upper bound on a print
)
P["slot_w"] = 2 * P["strap_t"] + P["strap_gap"] + 2 * P["slot_fit"]      # 13.2
P["slot_h"] = P["strap_h"] + 2 * P["slot_fit"]                           # 20.6
P["block_w"] = P["slot_w"] + 2 * P["block_wall"]                         # 18.8
P["block_h"] = P["slot_h"] + 2 * P["block_wall"]                         # 26.2
P["lug_tip"] = P["lug_drop"] + P["lug_below"]                            # lowest printed point, below the straps
HOLDER_LOW = AF["tray_top"] + AF["tray_t"] + AF["strap_t"]               # 35.5, lowest part of the stock holder
SKID_TOP = AF["skid_z"] - AF["skid_d"] / 2                               # 142.0

# ---- the leg, from airframe.py: one tube per side, down and outward
LEG_TOP = V(AF["pole_x"], AF["pole_top_cl"] / 2, AF["pole_top"])
LEG_BOT = V(AF["pole_x"], AF["skid_cl"] / 2, -AF["skid_z"])
RUN, DROP = LEG_BOT.y - LEG_TOP.y, LEG_TOP.z - LEG_BOT.z
SLANT = math.degrees(math.atan2(RUN, DROP))          # 17.54 degrees from vertical
DY_DH = RUN / DROP                                   # how far one leg moves out per mm of depth
COS_S = DROP / math.hypot(RUN, DROP)
SIN_S = RUN / math.hypot(RUN, DROP)

# ---- two numbers the bar/collar junction fixes, rather than being chosen by eye. Both exist because the bar is a
# flat-sided slab and the collar is a tube, and the two have to meet without a step.
#
# The width. The bar's root is cut by a cylinder of the collar's own diameter, so its sides have to reach that
# diameter or the collar stands proud of them and you see a band of tube between the two. Exactly `collar_od` would
# make the sides tangent to the bore cylinder and feather to nothing at the parting plane, which is not printable, so
# the fan stops half a millimetre short: its flat side then runs into the tube along one shallow crease that the
# fillet pass below rounds away, instead of a 2 mm ledge.
P["fan_w"] = P["collar_od"] / 2 - 0.5
#
# The length. The envelope cut carves the bar's root to the tube. The collar has to reach as far along the leg as
# that carved surface does, or the cut runs off the end of the tube and leaves the bar hanging over a flat annular
# face with nothing behind it. `reach` below measures how far, which is what sets the collar's length: nothing about
# the grip does.


def leg_y(h):
    """Half the distance between the leg axes at depth h below the rail axis."""
    return LEG_TOP.y + (h + LEG_TOP.z) * DY_DH


def leg_point(h):
    return V(AF["pole_x"], leg_y(h), -h)


def depth_for(yl):
    """The inverse: at what depth are the leg axes 2*yl apart."""
    return (yl - LEG_TOP.y) / DY_DH - LEG_TOP.z


def reach(taper, R=P["collar_od"] / 2):
    """How far along the leg, from the collar's middle, the envelope cut carves the bar's root.

    Walk out from the collar axis. At distance `u` the bar's top edge is at a height the taper fixes, and that point's
    coordinates along and across the leg follow straight away, because the frames differ by the leg's `SLANT`. The
    cut only exists while the across-the-leg coordinate is still on the tube, so the answer is the largest
    along-the-leg coordinate reached before it runs off. Sampled rather than solved: the edge is piecewise linear
    and one closed form per taper is not worth having. For a bar of constant depth this returns
    (strap_h/2 + R sin) / cos, which is the number the straight version used.
    """
    best = 0.0
    for i in range(801):
        u = (taper + 20.0) * i / 800
        z0 = (P["root_h"] + (P["strap_h"] - P["root_h"]) * min(1.0, u / taper)) / 2
        for z in (z0, -z0):
            if abs(-u * COS_S + z * SIN_S) > R:          # off the end of the tube: nothing is carved here
                continue
            best = max(best, abs(u * SIN_S + z * COS_S))
    return best


# ---- the hole row. The lowest setting is the one the ground allows, and that fixes the outermost hole; the rest
# step inwards by the pitch.
#
# Four quantities here chase each other: the collar's length comes from how far the carved root reaches, that
# reach from where the bar stops tapering, the taper from the innermost hole (the coupler must be able to slide over
# a plain bar), the hole row from how low the mount may sit, and that last one from the collar's length again. Four
# passes settle it; the loop asserts that it has.
H_GROUND = GROUND - P["clear_ground"] - P["lug_tip"]
H_HOLDER = HOLDER_LOW + P["clear_holder"] + P["block_h"] / 2
P["collar_len"], REACH, HOLE_D, TAPER = 30.0, 0.0, [], 30.0
for _round in range(4):
    was = P["collar_len"]
    H_SKID = SKID_TOP - P["clear_skid"] - P["collar_len"] / 2 * COS_S
    H_LOW = round(min(H_GROUND, H_SKID), 1)
    HOLE_D = [round(leg_y(H_LOW), 1) - i * P["strap_pitch"] for i in range(P["strap_holes"])]   # from the collar axis
    TAPER = HOLE_D[-1] - P["block_len"] / 2        # the nearest the coupler block ever gets to the collar
    REACH = reach(TAPER)
    P["collar_len"] = 2 * math.ceil(REACH + 0.5)
assert P["collar_len"] == was, "collar length did not settle"


def settings():
    """Every (hole a, hole b) a pair of straps can be pinned at: the same hole on both, or one hole apart."""
    out = []
    for i in range(P["strap_holes"]):
        for j in (i, i + 1):
            if j >= P["strap_holes"]: continue
            yl = (HOLE_D[i] + HOLE_D[j]) / 2
            h = depth_for(yl)
            if h < H_HOLDER: continue                                       # the block would foul the stock holder
            if GROUND - (h + P["lug_tip"]) < P["clear_ground"] - 0.6: continue   # the lug would be on the ground
            if SKID_TOP - (h + P["collar_len"] / 2 * COS_S) < P["clear_skid"]: continue   # the collar would hit the skid
            a = h + P["lug_drop"]
            out.append(dict(holes=(i + 1, j + 1), h=h, yl=yl, y_block=(HOLE_D[i] - HOLE_D[j]) / 2,
                            span=2 * yl, anchor=a, body_z=-(a + BODY_Z) * 1e-3,
                            tip_above_ground=GROUND - (h + P["lug_tip"])))
    return sorted(out, key=lambda s: s["anchor"])


SET = settings()
WHICH = int(os.environ.get("MOUNT_SET", len(SET)))              # 1-based; default the lowest, which is the one we fly
S = SET[WHICH - 1]
H = S["h"]
YL = S["yl"]
Z_BAR = -H                                                     # the straps' centre line
Z_PIN = -(H + P["lug_drop"])                                   # the anchor bolt

LOG = []
def say(*a):
    line = " ".join(str(x) for x in a)
    LOG.append(line); print(line, flush=True)


PARTS = []       # name, shape, colour, group, mass in g or density in g/mm3
def add(name, shape, colour, group, mat):
    PARTS.append((name, shape, colour, group, mat)); return shape


C = dict(abs=(0.20, 0.45, 0.70), abs2=(0.16, 0.36, 0.58), steel=(0.62, 0.64, 0.67), ring=(0.75, 0.70, 0.35),
         rope=(0.90, 0.80, 0.55))


def yz_round(pts, r, x0, x1):
    """A profile drawn as (y, z) with its corners rounded, extruded along x. round_prism works in the x-y plane, so
    the result is turned by the 120 degree rotation about (1,1,1), which takes x to y, y to z and z to x."""
    s = round_prism(pts, r, x0, x1)
    s.rotate(V(0, 0, 0), V(1, 1, 1), 120)
    return s


def xz_round(pts, r, y0, y1):
    """The same for a profile drawn as (x, z), extruded across y."""
    s = round_prism(pts, r, -y1, -y0)
    s.rotate(V(0, 0, 0), V(1, 0, 0), 90)
    return s


def soften(s, r, name, min_len=10.0, span=0.12):
    """Blend the long edges a profile could not round: the convex arrises left where two profiles were fused, and the
    concave lines where the bar and the ears run into the collar's tube. Those last ones are the "mating surfaces"
    that read as separate pieces, and a blend there adds material, so the volume is allowed to move either way.

    OCC refuses some edges and, worse, can hand back a valid solid with a nonsense bounding box, so this goes one edge
    at a time and keeps a result only if the solid count, the volume and the bounding box all stay sane. Edge numbers
    change after every successful fillet, so the targets are remembered by their midpoints and found again each time.
    """
    b0, v0 = s.BoundBox, s.Volume
    targets = [e.CenterOfMass for e in s.Edges if len(e.Vertexes) == 2 and e.Length > min_len]
    n = 0
    for pt in targets:
        here = [e for e in s.Edges if len(e.Vertexes) == 2 and (e.CenterOfMass - pt).Length < 1e-6]
        if len(here) != 1:
            continue
        try:
            t = s.makeFillet(r, here)
        except Exception:
            continue
        b1 = t.BoundBox
        if (len(t.Solids) == 1 and v0 * (1 - span) < t.Volume < v0 * (1 + span)
                and all(abs(getattr(b1, k) - getattr(b0, k)) < 0.01 for k in ("XLength", "YLength", "ZLength"))):
            s, n = t, n + 1
    SOFT.append(f"{name}: {n} of {len(targets)} long edges blended by {r} mm")
    return s


SOFT = []


def hexagon(x, y, r):
    return [(x + r * math.cos(math.radians(60 * i)), y + r * math.sin(math.radians(60 * i))) for i in range(6)]


def to_leg(s, h, side=1):
    """A shape drawn in the collar's own frame (z up the leg, y across it, positive outboard and up, x fore and aft,
    origin at the middle of the collar) put where that collar sits on the leg at depth h."""
    t = s.copy()
    t.rotate(V(0, 0, 0), V(1, 0, 0), SLANT)
    t.translate(leg_point(h))
    if side < 0:
        t.rotate(V(AF["pole_x"], 0, 0), V(0, 0, 1), 180)
    return t


def turned(s):
    """The far-side part: the same print turned 180 degrees about the vertical line through the leg plane, which
    swaps the leg it grips, the way the strap faces and the side of the block it lies on, all at once."""
    t = s.copy()
    t.rotate(V(AF["pole_x"], 0, 0), V(0, 0, 1), 180)
    return t


def leg_envelope(h, r, length=400.0):
    """A cylinder on the leg axis, long enough to trim anything that would run into the leg or the collar."""
    d = (LEG_BOT - LEG_TOP).normalize()
    return Part.makeCylinder(r, length, leg_point(h) - d * (length / 2), d)


# ------------------------------------------------------------------ the collar, drawn in its own frame
def collar_half(cap=False):
    """Half a split clamp: the cylinder cut on the parting plane, plus an ear either side of the tube for its bolt.
    `cap` is the outboard half; the other one carries the strap. The bore is a whole-circle cut in each half, and
    because the halves start `gap` apart the opening is that much oval until the bolts close it."""
    g, L, R = P["gap"] / 2, P["collar_len"], P["collar_od"] / 2
    sign = 1 if cap else -1                                   # the strap leaves towards -y in this frame
    y0, y1 = (g, 30.0) if cap else (-30.0, -g)
    s = cyl(R, -L / 2, L / 2).common(box(-40, 40, y0, y1, -L / 2 - 1, L / 2 + 1))
    # the ear: thick where it meets the tube and thinner at its tips, so it grows out of the cylinder rather than
    # being a slab stuck on the side of it. Its face on the parting plane stays flat, because that is what clamps.
    out, thin, thick = R + P["flange_out"], sign * (g + P["flange_t"]), sign * (g + P["flange_thick"])
    ear = round_prism([(-out, sign * g), (-out, thin), (-(R - 2), thick), (R - 2, thick), (out, thin), (out, sign * g)],
                      P["flange_r"], -L / 2, L / 2)
    s = s.fuse(ear).removeSplitter()
    s = s.cut(cyl(P["bore"] / 2, -L / 2 - 1, L / 2 + 1))      # the tube
    for sx in (1, -1):                                        # the clamp bolts, across the parting plane
        s = s.cut(Part.makeCylinder(P["hole"] / 2, 40, V(sx * P["bolt_out"], sign * 20, 0), V(0, -sign, 0)))
    return s.removeSplitter()


def strap_bar(side=1):
    """The bar itself, drawn where it flies: horizontal, standing on edge, from the collar in to past the middle.
    The two of them lie face to face, each on its own side of the leg plane, which is what lets one print serve both
    ends once it is turned round.

    It is the intersection of two rounded profiles, which is what makes the root a shape rather than a butt joint:

    * seen from the side (y-z), the bar is `strap_h` deep where the coupler grips it and tapers to `root_h` at the
      collar;
    * seen from above (x-y), it is `strap_t` thick along its length and **fans out to the collar's own width** over
      the last `fan_len`, centred on the leg axis, not on the bar.

    The fan is what makes the bar run into the tube instead of landing on it. Its flat sides reach to within half a
    millimetre of the `collar_od` cylinder the envelope cut uses, so each side meets the tube along one shallow
    crease roughly 3.4 mm off the parting plane, with the collar's own material right behind it; `soften` then
    rounds that crease away.

    The depth taper is there because the bending moment is not: the bar is a beam between the two clamps loaded in
    the middle, so the moment falls off linearly to nothing at each collar. Carrying 20 mm of depth all the way to
    the tube buys no strength and costs a longer collar, because the collar has to cover whatever the envelope cut
    carves. Both the taper and the fan have to be finished by `TAPER` = `HOLE_D[-1] - block_len/2` from the collar
    axis, because inside that the coupler block has to be able to slide over a plain bar that fills its sleeve.
    """
    x0 = AF["pole_x"] + P["strap_gap"] / 2
    h, hr = P["strap_h"] / 2, P["root_h"] / 2
    tip = YL - P["strap_len"]
    s = yz_round([(YL, Z_BAR + hr), (YL - TAPER, Z_BAR + h), (tip, Z_BAR + h),
                  (tip, Z_BAR - h), (YL - TAPER, Z_BAR - h), (YL, Z_BAR - hr)],
                 P["edge_r"], AF["pole_x"] - P["fan_w"], AF["pole_x"] + P["fan_w"])
    xa, xb, fn = AF["pole_x"] - P["fan_w"], AF["pole_x"] + P["fan_w"], P["fan_len"]
    s = s.common(round_prism([(xb, YL + 2), (xb, YL - P["fan_hold"]), (x0 + P["strap_t"], YL - fn),
                              (x0 + P["strap_t"], tip), (x0, tip), (x0, YL - fn), (xa, YL - P["fan_hold"]),
                              (xa, YL + 2)],
                             P["edge_r"], Z_BAR - P["strap_h"], Z_BAR + P["strap_h"]))
    s = s.cut(leg_envelope(H, P["collar_od"] / 2))            # it starts at the collar's outside
    for d in HOLE_D:                                          # the row that sets how far it goes into the coupler
        s = s.cut(Part.makeCylinder(P["hole"] / 2, P["strap_t"] + 4, V(x0 - 2, YL - d, Z_BAR), V(1, 0, 0)))
    return s.removeSplitter()


def strap_part():
    """One printed piece: the inboard collar half with the bar on it."""
    return to_leg(collar_half(False), H).fuse(strap_bar()).removeSplitter()


# ------------------------------------------------------------------ the coupler block and its anchor lug
def block():
    """The sleeve both straps slide through, one M3 through block and both straps, and a lug under it with the one
    anchor hole. The lug is not a blade stuck on the bottom: it is the block's own width in x and tapers out of the
    block's underside in y, so the two are one body with no step between them. Down the middle of it runs a 4.2 mm
    channel the D-ring's wire drops into, crossed by the pin, so the ring cannot come off while the pin is in and the
    pin carries it in double shear. The channel is centred on x = 0, the drone's centre line, so the cable hangs from
    the centre of the airframe and not from the leg plane."""
    yb, L = S["y_block"], P["block_len"] / 2
    x0, x1 = AF["pole_x"] - P["block_w"] / 2, AF["pole_x"] + P["block_w"] / 2
    zt, zb = Z_BAR + P["block_h"] / 2, Z_BAR - P["block_h"] / 2
    s = xz_round([(x0, zb), (x1, zb), (x1, zt), (x0, zt)], P["edge_r"], yb - L, yb + L)
    # the lug: the block's width in x, tapering in y from the whole underside down to a narrow tip at the pin
    ly, zp = P["lug_tip_y"] / 2, Z_PIN - P["lug_below"]
    lug = yz_round([(yb - L, zb + 1), (yb - ly, zb + 1 - P["lug_taper"]), (yb - ly, zp),
                    (yb + ly, zp), (yb + ly, zb + 1 - P["lug_taper"]), (yb + L, zb + 1)],
                   P["edge_r"], x0, x1)
    s = s.fuse(lug).removeSplitter()
    s = s.cut(box(AF["pole_x"] - P["slot_w"] / 2, AF["pole_x"] + P["slot_w"] / 2,
                  yb - 2 * L, yb + 2 * L, Z_BAR - P["slot_h"] / 2, Z_BAR + P["slot_h"] / 2))   # the straps
    s = s.cut(box(-P["lug_slot"] / 2, P["lug_slot"] / 2, yb - 2 * L, yb + 2 * L,
                  zp - 2, zb - P["lug_slot_top"]))                                   # the ring's channel
    s = s.cut(Part.makeCylinder(P["hole"] / 2, P["block_w"] + 4, V(x0 - 2, yb, Z_PIN), V(1, 0, 0)))   # the pin
    s = s.cut(Part.makeCylinder(P["hole"] / 2, P["block_w"] + 4, V(x0 - 2, yb, Z_BAR), V(1, 0, 0)))   # the lock bolt
    return s.removeSplitter()


# ------------------------------------------------------------------ the fittings, drawn only to be looked at
def ring():
    """A 20 mm D-ring on the anchor pin, the same fitting as the rig end. It hangs in the y-z plane, inside the
    lug's channel, which is why the channel runs along the block and the pin across it."""
    r = (P["ring_d"] - P["ring_wire"]) / 2
    return Part.makeTorus(r, P["ring_wire"] / 2, V(0, S["y_block"], Z_PIN - r), V(1, 0, 0))


def pin():
    w = P["block_w"]
    x0 = AF["pole_x"] - w / 2 - 4
    b = Part.makeCylinder(1.5, w + 8, V(x0, S["y_block"], Z_PIN), V(1, 0, 0))
    head = prism(hexagon(0, 0, P["m3_head"] / 2 / math.cos(math.radians(30))), 0, 2.4)
    head.rotate(V(0, 0, 0), V(0, 1, 0), 90); head.translate(V(x0, S["y_block"], Z_PIN))
    return b.fuse(head)


def cable(length=70.0, deg=28.65):
    """Where the rope leaves, at about the angle the formation trains at. The pin runs across the block, so the ring
    swings in the y-z plane and the rope leaves in it too, which is the plane this drone pulls the payload in."""
    d = V(0, -math.sin(math.radians(deg)), -math.cos(math.radians(deg)))
    return Part.makeCylinder(1.0, length, V(0, S["y_block"], Z_PIN - P["ring_d"] + 3.0), d)


# ------------------------------------------------------------------ build
# Every printed piece gets a last pass that takes the arris off its long straight edges: the profiles are drawn with
# rounded corners already, but a fuse of two profiles leaves a sharp line where they meet. `soften` keeps the result
# only if the solid count, the volume and the bounding box all stay sane, because OCC can return nonsense here.
STRAP = soften(strap_part(), 1.2, "Strap", min_len=14.0)
CAP = soften(to_leg(collar_half(True), H), 1.0, "Cap", min_len=14.0)
BLOCK = soften(block(), 1.2, "Block", min_len=14.0)
add("Strap_left", STRAP, C["abs"], "Mount", P["abs_rho"])
add("Strap_right", turned(STRAP), C["abs"], "Mount", P["abs_rho"])
add("Cap_left", CAP, C["abs2"], "Mount", P["abs_rho"])
add("Cap_right", turned(CAP), C["abs2"], "Mount", P["abs_rho"])
add("Block", BLOCK, C["abs"], "Mount", P["abs_rho"])

for side, tag in ((1, "left"), (-1, "right")):
    for sx in (1, -1):
        b = Part.makeCylinder(1.5, P["gap"] + 2 * P["flange_t"] + 8,
                              V(sx * P["bolt_out"], -(P["gap"] / 2 + P["flange_t"] + 4), 0), V(0, 1, 0))
        add(f"ClampBolt_{tag}_{sx:+d}", to_leg(b, H, side), C["steel"], "Fasteners", 1.9)      # M3 x 16 and its nut
lock = Part.makeCylinder(1.5, P["block_w"] + 10, V(AF["pole_x"] - P["block_w"] / 2 - 5, S["y_block"], Z_BAR), V(1, 0, 0))
add("LockBolt", lock, C["steel"], "Fasteners", 2.3)                                            # M3 x 25 and its nut
add("Pin", pin(), C["steel"], "Fasteners", 1.9)
add("DRing", ring(), C["ring"], "Cable", 6.0)
add("Rope", cable(), C["rope"], "Cable", 1.0)

REF = AIR.reference_parts()


# ------------------------------------------------------------------ what it has to miss
def clashes(limit=0.5):
    """Mount against airframe, and the mount's own pieces against each other: that is what proves the straps really
    do slide inside the block without touching it, and that the collar halves do not meet before the tube."""
    out = []
    mine = [(n, s) for n, s, _, g, _ in PARTS if g == "Mount"]
    hang = [(n, s) for n, s, _, g, _ in PARTS if g == "Cable"]
    for n, s in mine + hang:
        for m, t, _, g in REF:
            # the clamp is meant to bite the leg: its bore is drawn under the tube so that tightening grips it
            if "Pole" in m and ("Strap" in n or "Cap" in n): continue
            if not s.BoundBox.intersect(t.BoundBox): continue
            v = s.common(t).Volume
            if v > limit: out.append((n, m, round(v, 2)))
    for i, (n, s) in enumerate(mine):
        for m, t in mine[i + 1:] + hang:
            if not s.BoundBox.intersect(t.BoundBox): continue
            v = s.common(t).Volume
            if v > limit: out.append((n, m, round(v, 2)))
    return out


for n, s, _, g, _ in PARTS:
    if g == "Mount" and len(s.Solids) != 1:
        say(f"WARNING {n} is {len(s.Solids)} solids, not one")

cl = clashes()
say(f"drone mount v0.2: collars {P['collar_od']:.0f} over {AF['pole_d']:.0f} mm legs at {H:.1f} below the rails, "
    f"{S['span']:.1f} apart, straps pinned on holes {S['holes'][0]} and {S['holes'][1]}, "
    f"anchor {S['anchor']:.1f} below the rails (setting {WHICH} of {len(SET)})")
say("clash check (mount vs airframe, and mount vs itself):", "nothing touches" if not cl else cl)
for line in SOFT: say("  " + line)
bite = [(n, round(sum(sh.common(t).Volume for m, t, _, g in REF if "Pole" in m), 1))
        for n, sh, _, g, _ in PARTS if g == "Mount" and ("Strap" in n or "Cap" in n)]
say(f"  each collar half bites its leg by {dict(bite)} mm3, and nothing else of the mount touches a leg: that is how "
    f"both halves are shown to be on the tube, on both sides")
say(f"  the bore is {AF['pole_d'] - P['bore']:.1f} mm under the leg and the halves start {P['gap']:.1f} apart, so the "
    f"bolts pull them together onto the tube instead of the halves meeting first")
say(f"  the junction: the bar's fan is {2 * P['fan_w']:.0f} wide against a {P['collar_od']:.0f} collar, so its flat "
    f"sides die into the tube instead of landing on it, and the collar is {P['collar_len']:.0f} long because the "
    f"carved root reaches {REACH:.1f} mm up the leg from the collar's middle: anything shorter and the root hangs "
    f"over the end face")
USED = sorted({h for s in SET for h in s["holes"]})
say(f"  the hole row: {P['strap_holes']} at {P['strap_pitch']:.0f} mm pitch, {HOLE_D[-1]:.1f} to {HOLE_D[0]:.1f} from "
    f"the collar axis, so it runs {HOLE_D[0] - HOLE_D[-1]:.0f} of the bar's {P['strap_len']:.0f} mm. The pitch cannot "
    f"go below about {P['hole'] + 2.8:.0f} mm with a {P['hole']:.1f} hole in a {P['strap_t']:.0f} mm bar, so this is "
    f"the finest row the bar takes")
say(f"  holes {USED} are reachable and put the collars {SET[0]['h']:.1f} to {SET[-1]['h']:.1f} below the rails, which "
    f"is the whole of the leg that is free: above {H_HOLDER:.1f} the block fouls the stock battery tray "
    f"({HOLDER_LOW:.1f} down), below {H_LOW:.1f} the lug reaches the ground. "
    + ("" if len(USED) == P["strap_holes"] else
       f"Hole(s) {[h for h in range(1, P['strap_holes'] + 1) if h not in USED]} are drilled for the case where the "
       f"stock tray is gone and the block can go higher; with it in place nothing reaches them"))
say(f"  stock holder reaches {HOLDER_LOW:.1f} below the rails, the block's top is at "
    f"{H - P['block_h'] / 2:.1f}: {H - P['block_h'] / 2 - HOLDER_LOW:+.1f} mm of clearance")
say(f"  lug tip {H + P['lug_tip']:.1f} below the rails, ground at {GROUND:.1f}: "
    f"{S['tip_above_ground']:+.1f} mm of clearance")
say(f"  the collar's lower end is {H + P['collar_len'] / 2 * COS_S:.1f} down, the skid tube starts at {SKID_TOP:.1f}: "
    f"{SKID_TOP - H - P['collar_len'] / 2 * COS_S:+.1f} mm of clearance")
say(f"  the D-ring hangs to {H + P['lug_drop'] + P['ring_d'] - P['ring_wire'] / 2:.1f} down, "
    f"{GROUND - H - P['lug_drop'] - P['ring_d'] + P['ring_wire'] / 2:+.1f} mm from the ground: it rests on the "
    f"ground when the drone is parked, as v0.1's did")
def engaged(hole):
    """How much of a strap lies inside the block when it is pinned on `hole`. The pinned hole always lands on the
    block's middle, where the lock bolt is, so the strap reaches past the middle by whatever is left of its length,
    and at the shallow settings it goes right through and the whole 44 mm is filled."""
    return min(P["block_len"], P["block_len"] / 2 + P["strap_len"] - HOLE_D[hole - 1])


worst = min(engaged(h) for s in SET for h in s["holes"])
say(f"  at this setting the straps have {engaged(S['holes'][0]):.1f} and {engaged(S['holes'][1]):.1f} mm of "
    f"themselves inside the {P['block_len']:.0f} mm block, and over every setting never under {worst:.1f}: the lock "
    f"bolt is at the block's middle, so a pinned strap always reaches it with {worst - P['block_len'] / 2:.1f} mm "
    f"to spare")

# ------------------------------------------------------------------ how much the cable may pull
# A beam between the two clamps, loaded in the middle. The clamps are taken as pins: a clamp that cannot hold the end
# moment rocks a little on the tube and becomes one, so assuming fixity would flatter the part. The rope's vertical
# component bends the bar; its inward component is nearly all axial (a few hundredths of a MPa on 119 mm2) except for
# the couple it makes about the bar's centre line, `lug_drop` below it, which is included.
#
# The block and the straps slide on each other with `slot_fit` of clearance and one bolt, so they are not a composite
# section: each bends about its own centroid and they share the moment in proportion to their second moments.
SLAB = 0.6                      # how thick a cut has to be for the volume to be worth dividing by it


def at(solid, y):
    """Area, second moment about the horizontal axis through the section's own centroid, and section modulus."""
    sl = solid.common(box(-200, 200, y - SLAB / 2, y + SLAB / 2, -400, 100))
    parts = [x for x in sl.Solids if x.Volume > 1e-6]
    if not parts:
        return None
    vol = sum(x.Volume for x in parts)
    zc = sum(x.Volume * x.CenterOfMass.z for x in parts) / vol
    # MatrixOfInertia.A11 is the integral of (y^2 + z^2) dV about each piece's own centre of mass; for a slab this
    # thin the y term is at most SLAB^2/12 of the volume, so it is the section's own second moment. Shift to the
    # common centroid and divide out the thickness to get the area properties.
    ixx = sum(x.MatrixOfInertia.A11 + x.Volume * (x.CenterOfMass.z - zc) ** 2 for x in parts)
    zmax = max(abs(sl.BoundBox.ZMax - zc), abs(zc - sl.BoundBox.ZMin))
    return vol / SLAB, ixx / SLAB, ixx / SLAB / zmax


ROPE_DEG = 28.65                                             # about the angle the formation trains at
F_DOWN, F_IN = math.cos(math.radians(ROPE_DEG)), math.sin(math.radians(ROPE_DEG))
PIECES = [("strap", STRAP), ("strap2", turned(STRAP)), ("block", BLOCK)]
BEND = (0.0, 0.0, "")
for y in [0, 6, 12, 18, 21, P["block_len"] / 2 + 0.5, 24, 30, 40, 50, 60, 70]:
    here = [(n, at(sh, y)) for n, sh in PIECES]
    here = [(n, v) for n, v in here if v]
    itot = sum(v[1] for _, v in here)
    m = F_DOWN / 2 * (YL - y) + F_IN * P["lug_drop"] / 2 * (1 - y / YL)     # per newton of rope tension
    for n, v in here:
        sig = m * v[1] / itot / v[2]
        if sig > BEND[1]:
            BEND = (y, sig, n)
cheek = (P["block_w"] - P["lug_slot"]) / 2
PATHS = [("pin bearing in the lug", 45.0 * 2 * cheek * P["hole"]),
         ("lug torn out under the pin", 20.0 * 4 * cheek * (P["lug_below"] - P["hole"] / 2)),
         ("lug pulled apart across its print layers", 18.0 * 2 * cheek * (P["lug_tip_y"] - P["hole"])),
         ("M3 pin in double shear", 240.0 * 2 * 7.07),
         # friction, not strength: 2 bolts a collar, and an M3 nut on an ABS ear creeps above about 350 N
         ("a collar sliding down its leg", 2 * 0.30 * 2 * 350.0 / (F_DOWN / 2 * COS_S))]
say(f"how hard the cable may pull, rope {ROPE_DEG:.0f} deg off vertical and anchored {P['lug_drop']:.0f} below the "
    f"bar, bar pinned at the clamps:")
say(f"  bending governs, {BEND[1]:.4f} MPa per newton of rope tension, in the {BEND[2]} {BEND[0]:.1f} mm off the "
    f"centre line, where the bar leaves the coupler and carries the span on its own")
for lim, lbl in ((30.0, "ABS in-layer, optimistic"), (20.0, "with a printed-part knockdown"),
                 (12.0, "working, 2.5 on 30")):
    say(f"    {lim:4.0f} MPa {lbl:30s} {lim / BEND[1]:5.0f} N of rope, "
        f"{lim / BEND[1] * F_DOWN * 3 / 9.81:5.1f} kg of payload shared by three drones")
say("  every other path is far above that: " + ", ".join(f"{n} {v:.0f} N" for n, v in PATHS))

# ------------------------------------------------------------------ mass, inertia and the settings
rows = [(n, g, *mass_cg(s, m)) for n, s, _, g, m in PARTS]
groups = {}
for n, g, m, c in rows: groups[g] = groups.get(g, 0) + m
say("mass estimate (ABS 1.05 g/cm3 at 90 % fill, so an upper bound; steel from the drawn volume; nothing weighed)")
for n, g, m, c in sorted(rows):
    if g == "Mount": say(f"    {n:14s} {m:5.1f} g")
for g in sorted(groups): say(f"  {g:12s} {groups[g]:6.1f} g")
flying = [body_inertia(s, m) for n, s, _, g, m in PARTS if g in ("Mount", "Fasteners")]
M, c, I = combine(flying)
say(f"  {'per drone':12s} {M:6.1f} g  (mount and fasteners, no rope or ring)")
say(f"  centre of mass {c.x:+.1f} {c.y:+.1f} {c.z:+.1f} mm from the rail axis, so "
    f"{-(c.z) + BODY_Z:.1f} mm below the body origin")
say(f"  inertia about it (g mm2): Ixx {I[0][0]:.0f}  Iyy {I[1][1]:.0f}  Izz {I[2][2]:.0f}")

say(f"settings (hole 1 is the outermost; both straps on the same hole keeps the anchor on the centre line, one hole "
    f"apart moves it {abs(P['strap_pitch'] / 2):.0f} mm off it):")
for i, s in enumerate(SET):
    say(f"  {i + 1}: holes {s['holes'][0]} and {s['holes'][1]}, collars {s['h']:5.1f} down, {s['span']:5.1f} apart, "
        f"anchor {s['anchor']:5.1f} down, body z {s['body_z']:+.4f} m, lug {s['tip_above_ground']:4.1f} above ground, "
        f"block {s['y_block']:+.1f} off centre")

# ------------------------------------------------------------------ files
pd = os.path.join(OUT, "print"); os.makedirs(pd, exist_ok=True)
for old in [f for f in os.listdir(pd) if f.endswith(".stl")]: os.remove(os.path.join(pd, old))


def upright(s, rots):
    """Lay a part on the bed the way it should be printed. Picked by measuring, not by eye: see `bed` below.

    * The **strap** goes on the bed with the bar on edge, as it flies but turned over: that way round the collar
      hangs 2.2 mm below the bar's underside instead of 5.9, which is the shelf the bar has to be supported on.
      Either way the layers are horizontal, so the bending stress along the bar stays inside a layer, and so does
      the clamp's hoop stress, because the collar's axis is within 17.5 degrees of vertical. The bar needs a flat
      support shelf 2.2 mm high under its whole length: the cheapest support there is, on a face nobody sees.
    * The **cap** is turned until the collar's axis is upright, which puts its flat end on the bed, the bore
      vertical (the most accurate way to print the hole that has to grip a tube) and the ears up as plain walls.
    * The **block** goes upside down, so the sleeve is a 13.2 mm bridge and the lug points up instead of needing
      support under it.
    """
    t = s.copy()
    for ax, deg in rots:
        t.rotate(V(0, 0, 0), V(*ax), deg)
    return t


def bed(s, limit=45.0):
    """What the part asks of the printer: how much of it lands on the bed, and how much of its surface faces
    downwards more steeply than `limit` from vertical, which is the surface a slicer has to prop up. Measured from
    the shape itself, so neither a change to a profile nor a change of orientation can quietly make a part
    unprintable. A gentle slope is not counted; a face lying on the bed is not counted either.

    Curved faces are judged by the normal at the middle of their parameter range, which is a flag, not a verdict.
    """
    b = s.BoundBox
    first = s.common(box(-900, 900, -900, 900, b.ZMin, b.ZMin + 0.3)).Volume / 0.3
    down, worst = 0.0, 0.0
    for f in s.Faces:
        u0, u1, v0, v1 = f.ParameterRange
        try:
            n = f.normalAt((u0 + u1) / 2, (v0 + v1) / 2)
        except Exception:
            continue
        if f.Orientation == "Reversed":
            n = -n
        if n.z < -math.cos(math.radians(limit)) and f.BoundBox.ZMax > b.ZMin + 0.3:
            down += f.Area
            worst = max(worst, f.Area)
    return first, down, worst


for n, s, rots in (("drone_mount_strap", STRAP, [((1, 0, 0), 180.0)]),
                   ("drone_mount_cap", CAP, [((1, 0, 0), -SLANT)]),
                   ("drone_mount_block", BLOCK, [((0, 1, 0), 180.0)])):
    t = upright(s, rots)
    b = print_stl(os.path.join(pd, n + ".stl"), t, lin=0.05, ang=0.15)
    first, over, worst = bed(t)
    say(f"  print/{n}.stl  {b.XLength:.0f} x {b.YLength:.0f} x {b.ZLength:.1f} mm, "
        f"{first:.0f} mm2 on the bed, {over:.0f} mm2 of it faces down past 45 deg (biggest face {worst:.0f})")

with open(os.path.join(OUT, "anchor_points.json"), "w") as fh:
    json.dump({"source": "castor-cad/drone_mount/drone_mount.py",
               "version": "v0.2, cross-bar on the landing gear legs",
               "frame": "drone body frame (middle of the arm plane), z up, metres",
               "rail_axis_below_body_origin_m": round(BODY_Z * 1e-3, 5),
               "ground_below_body_origin_m": round((GROUND - BODY_Z) * 1e-3, 5),
               "estimated": True, "flown_setting": WHICH,
               "settings": [{"setting": i + 1, "strap_holes": list(s["holes"]),
                             "collar_depth_below_rails_mm": round(s["h"], 1),
                             "leg_to_leg_mm": round(s["span"], 1),
                             "anchor_below_rails_mm": round(s["anchor"], 1),
                             "body_frame_z_m": round(s["body_z"], 4),
                             "block_off_centre_mm": round(s["y_block"], 1),
                             "lug_above_ground_mm": round(s["tip_above_ground"], 1)} for i, s in enumerate(SET)],
               "mass": si(*combine(flying))}, fh, indent=2)
    fh.write("\n")

with open(os.path.join(OUT, "mass_report.txt"), "w") as fh:
    fh.write("\n".join(LOG) + "\n")
Part.makeCompound([s for _, s, _, g, _ in PARTS if g != "Cable"]).exportStep(
    os.path.join(OUT, "CASTOR_drone_mount.step"))

ALL_PARTS = PARTS + [(n, s, c, g, 0) for n, s, c, g in REF]


def transparency(name, group):
    """The airframe is only there to fit against, so it is see-through; the mount itself is solid."""
    return {"Airframe": 70, "Battery": 55, "LandingGear": 55, "StockHolder": 35}.get(group, 0)


doc = new_doc("CASTOR_drone_mount", ALL_PARTS, transparency)
mount_f = os.path.join(OUT, "CASTOR_drone_mount.FCStd")
doc.saveAs(mount_f)
if not App.GuiUp:      # freecadcmd saves no view data at all, so the window would open this grey with everything hidden
    write_view_data(mount_f, ALL_PARTS, transparency, "castor-cad/drone_mount/drone_mount.py")
fit_window((("CASTOR_drone_mount", "viewIsometric"),))

if os.environ.get("MOUNT_SHOTS"):
    from lib import render; importlib.reload(render)
    def it(keep=lambda n, g: True):
        op = {"Airframe": 0.22, "Battery": 0.3, "LandingGear": 0.3, "StockHolder": 0.7}
        return [(s, c, op.get(g, 1.0)) for n, s, c, g, _ in ALL_PARTS if keep(n, g) and s.Volume > 0]
    def out(n): return os.path.join(OUT, n + ".png")
    up = (0, 0, 1)
    render.picture(out("drone_mount_iso"), it(), (1, -1.15, 0.6), up, zoom=1.2)
    render.picture(out("drone_mount_front"), it(), (-1, 0, 0.05), up, zoom=1.15)
    render.picture(out("drone_mount_side"), it(), (0, -1, 0), up, zoom=1.15)
    render.picture(out("drone_mount_bare"), it(lambda n, g: g in ("Mount", "Fasteners", "Cable")), (0.9, -1, 0.45), up,
                   zoom=1.2)
    # the joint, with the block see-through, which is the only way the straps inside it show
    see = [(s, c, 0.3 if n == "Block" else 1.0) for n, s, c, g, _ in ALL_PARTS if g in ("Mount", "Fasteners", "Cable")]
    render.picture(out("drone_mount_joint"), see, (-0.8, -1, 0.35), up, focus=(0, S["y_block"], Z_BAR - 6), scale=70)
    # the three prints as they go on the bed, which is the view that shows whether the sections mate or merely touch
    bed, x = [], 0.0
    for s, rots, gap in ((STRAP, [((1, 0, 0), 180.0)], 40.0), (CAP, [((1, 0, 0), -SLANT)], 34.0),
                         (BLOCK, [((0, 1, 0), 180.0)], 0.0)):
        t = upright(s, rots); b = t.BoundBox
        t.translate(V(-b.Center.x + x, -b.Center.y, -b.ZMin)); bed.append((t, C["abs"], 1.0))
        x += b.XLength / 2 + gap
    render.picture(out("drone_mount_prints"), bed, (0.35, -1, 0.75), up, zoom=1.25)
    render.picture(out("drone_mount_anchor"),
                   [(s, c, 0.35 if n == "Block" else 1.0) for n, s, c, g, _ in ALL_PARTS
                    if g in ("Mount", "Fasteners", "Cable")],
                   (-1, -0.6, 0.25), up, focus=(0, S["y_block"], Z_PIN + 4), scale=44)
