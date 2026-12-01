# CASTOR payload rig, concept v0.1 (2026-12-01). FreeCAD 1.0 generator.
#   headless:  freecadcmd payload_rig.py          (geometry + mass report + STEP)
#   GUI:       freecad payload_rig.py             (adds colours, saves .FCStd, screenshots if RIG_SHOTS=1)
# Units mm. z = 0 is the payload interface plane (rig receiver underside = payload adapter top face).
# x points at mounting point 0. Mounting points sit every 45 deg on a 300 mm radius.
import os, math
import FreeCAD as App
import Part
from FreeCAD import Vector as V

OUT = os.environ.get("RIG_OUT", os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd())

P = dict(
    n_points=8,            # mounting points, equal spacing
    servo_points=(0, 3, 5),  # indices with a servo + cable (3-drone demo: 0, 135, 225 deg)
    anchor_r=300.0,        # cable pin radius
    hub_r=125.0,           # solid hub region (avionics)
    plate_r=325.0,         # plate outer radius: the mounting points sit on this cylinder's rim
    rim_r0=270.0,          # inner edge of the rim band
    plate_t=3.0,           # plywood / CF plates
    gap=25.0,              # between plates (root blocks, standoffs)
    z_bottom_plate=17.0,   # underside of the bottom (payload) plate
    tube_od=12.0, tube_id=10.0,
    block_r0=60.0, block_r1=108.0, block_w=20.0,
    lug_r=60.0, lock_deg=20.0,
)
ZB = P["z_bottom_plate"]; T = P["plate_t"]
ZB1 = ZB + T                 # top of bottom plate
ZT0 = ZB1 + P["gap"]         # underside of top plate
ZT1 = ZT0 + T                # top of top plate
ZA = (ZB1 + ZT0) / 2         # arm tube axis
PIN_DZ = 17.0                # pin above tube axis
ANG = [i * 360.0 / P["n_points"] for i in range(P["n_points"])]

# ---------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))

def cyl(r, z0, z1, x=0.0, y=0.0):
    return Part.makeCylinder(r, z1 - z0, V(x, y, z0))

def cyl_dir(r, length, p, d):
    return Part.makeCylinder(r, length, V(*p), V(*d))

def polar(r, deg):
    a = math.radians(deg); return r * math.cos(a), r * math.sin(a)

def rotz(shape, deg):
    s = shape.copy(); s.rotate(V(0, 0, 0), V(0, 0, 1), deg); return s

def hexprism(af, z0, z1, x, y):
    rc = af / math.sqrt(3)
    pts = [V(x + rc * math.cos(math.radians(60 * k)), y + rc * math.sin(math.radians(60 * k)), z0) for k in range(7)]
    return Part.Face(Part.makePolygon(pts)).extrude(V(0, 0, z1 - z0))

def holes_at(r_hole, radius, angles, z0, z1):
    return [cyl(r_hole, z0, z1, *polar(radius, a)) for a in angles]

def sector(r_in, r_out, a0, a1, z0, z1):
    outer = Part.makeCylinder(r_out, z1 - z0, V(0, 0, z0), V(0, 0, 1), a1 - a0)
    inner = Part.makeCylinder(r_in, z1 - z0, V(0, 0, z0), V(0, 0, 1), a1 - a0)
    return rotz(outer.cut(inner), a0)

PARTS = []   # (name, shape, colour, group, material or mass_g)
def add(name, shape, colour, group, mat):
    PARTS.append((name, shape, colour, group, mat))

C = dict(ply=(0.82, 0.68, 0.47), petg=(0.15, 0.15, 0.17), petg2=(0.95, 0.45, 0.10), cf=(0.12, 0.12, 0.12),
         al=(0.75, 0.75, 0.78), steel=(0.55, 0.55, 0.58), pcb=(0.05, 0.45, 0.15), blue=(0.10, 0.30, 0.75),
         servo=(0.15, 0.25, 0.65), red=(0.80, 0.10, 0.10), purple=(0.45, 0.20, 0.60), black=(0.05, 0.05, 0.05),
         batt=(0.20, 0.55, 0.85), cable=(0.95, 0.85, 0.10), payload=(0.95, 0.60, 0.20), white=(0.9, 0.9, 0.9))

# ---------------------------------------------------------------- hub plates
def plate(z0, top):
    s = cyl(P["plate_r"], z0, z0 + T)
    zc0, zc1 = z0 - 1, z0 + T + 1
    cut = []
    # lightening windows between the spokes (spokes run under each mounting point)
    cut += [sector(P["hub_r"] + 10, P["rim_r0"], a + 8, a + 37, zc0, zc1) for a in ANG]
    # rim windows between mounting points
    cut += [sector(P["anchor_r"] - 16, P["anchor_r"] + 12, a + a0, a + a1, zc0, zc1)
            for a in ANG for a0, a1 in ((8, 18), (27, 37))]
    # module bolts through rim block (local x = -18 and +4 from the pin radius)
    cut += holes_at(1.6, P["anchor_r"] - 18, ANG, zc0, zc1) + holes_at(1.6, P["anchor_r"] + 4, ANG, zc0, zc1)
    cut += holes_at(1.6, 117, [a + 22.5 for a in ANG], zc0, zc1)                                      # hub standoffs
    cut += holes_at(1.6, P["anchor_r"], [a + 22.5 for a in ANG], zc0, zc1)                            # rim standoffs
    if top:  # servo bodies drop through the top plate
        cut += [rotz(box(P["anchor_r"] - 32.4, P["anchor_r"] - 8.1, 11.4, 24.6, zc0, zc1), a) for a in ANG]
    if top:
        cut += [cyl(1.4, z0 - 1, z0 + T + 1, x, y) for x in (-39, 19) for y in (37.5, 86.5)]           # Pi 4 (M2.5)
        cut += [box(xa, xb, ya, yb, z0 - 1, z0 + T + 1) for xa, xb in ((-36, -14), (14, 36))
                for ya, yb in ((-71.5, -68.5), (-33.5, -30.5))]                                       # battery straps
        cut += [cyl(7, z0 - 1, z0 + T + 1, x, 0) for x in (-35, 35)]                                  # wire pass
        cut += [cyl(1.4, z0 - 1, z0 + T + 1, x, y) for x in (-89.5, -70.5) for y in (-28, 28)]       # PCA9685
    else:
        cut += holes_at(1.6, 25, [0, 90, 180, 270], z0 - 1, z0 + T + 1)                              # receiver
        cut += [cyl(6, z0 - 1, z0 + T + 1)]
        cut += [rotz(box(30, 52, -9, 9, z0 - 1, z0 + T + 1), a + 22.5) for a in ANG]                  # lightening
    return s.cut(cut)

add("TopPlate_avionics", plate(ZT0, True), C["ply"], "Hub", "ply")
add("BottomPlate_payload", plate(ZB, False), C["ply"], "Hub", "ply")
for i, a in enumerate(ANG):
    for tag, r in (("Hub", 117), ("Rim", P["anchor_r"])):
        x, y = polar(r, a + 22.5)
        add(f"Standoff{tag}_{i}", hexprism(5.5, ZB1, ZT0, x, y).cut(cyl(1.25, ZB1 - 1, ZT0 + 1, x, y)),
            C["al"], "Hub", "al")

# ---------------------------------------------------------------- mounting points on the rim
# local frame: x radial, y tangential, z = 0 on the top plate's top face; origin under the cable pin
BOLT_X = (-18.0, 4.0)
def rim_block():   # spacer between the plates under each module: closes the rim into a box section
    s = box(-24, 10, -10, 10, ZB1 - ZT1, ZT0 - ZT1)
    return s.cut([cyl(1.6, ZB1 - ZT1 - 1, 1, x, 0) for x in BOLT_X])

def bolts():
    out = []
    for x in BOLT_X:
        out.append(cyl(1.5, ZB - ZT1 - 2.5, 8, x, 0).fuse(cyl(2.75, 8, 11, x, 0)))
        out.append(hexprism(5.5, ZB - ZT1 - 2.4, ZB - ZT1, x, 0))
    return Part.makeCompound(out)

def module_body():
    s = box(-24, 10, -10, 10, 0, 8)
    s = s.fuse([box(-8, 8, -10, 10, 8, 25), box(-4, 4, 10, 14, 13, 21),
                box(-36.5, -4, 10, 26, 0, 5.5)])
    s = s.cut([box(-9, 9, -3.5, 3.5, 11, 26),                      # cable slot, open top and outside
               cyl_dir(1.6, 26, (0, -11, 17), (0, 1, 0)),          # pin bore
               box(-31.9, -8.6, 11.7, 24.3, -1, 6)]                # servo pocket
              + [cyl(1.6, -1, 12, x, 0) for x in BOLT_X]
              + [cyl(2.9, 8, 12, BOLT_X[0], 0)])                   # counterbore, inner bolt
    return s.removeSplitter()

def servo():  # MG90S-class dummy
    body = box(-31.65, -8.85, 11.9, 24.1, -10, 12.5)
    tabs = box(-36.5, -4, 11.9, 24.1, 5.5, 8.0)
    boss = cyl(5.9, 12.5, 16.5, -14.75, 18)
    return body.fuse([tabs, boss])

def horn_link_pin():
    hub = cyl(3.5, 16.5, 18.0, -14.75, 18)
    tip = (-7.68, 10.93)
    arm = cyl_dir(1.6, math.hypot(tip[0] + 14.75, tip[1] - 18), (-14.75, 18, 17.2),
                  (tip[0] + 14.75, tip[1] - 18, 0))
    pin = cyl_dir(1.5, 25, (0, -9, 17), (0, 1, 0))
    link = cyl_dir(0.8, math.hypot(tip[0], 16 - tip[1]), (tip[0], tip[1], 17.2), (-tip[0], 16 - tip[1], 0))
    return hub.fuse(arm), pin, link

def to_world(shape, deg):
    s = shape.copy(); s.translate(V(P["anchor_r"], 0, ZT1)); s.rotate(V(0, 0, 0), V(0, 0, 1), deg); return s

TH = math.radians(28.65)
for i, a in enumerate(ANG):
    g = f"Point_{i}_{int(a)}deg"
    add(f"RimBlock_{i}", to_world(rim_block(), a), C["petg"], g, "petg")
    add(f"ModuleBolts_{i}", to_world(bolts(), a), C["steel"], g, 3.4)
    add(f"ReleaseModule_{i}", to_world(module_body(), a), C["petg2"], g, "petg")
    horn, pin, link = horn_link_pin()
    add(f"ReleasePin_{i}", to_world(pin, a), C["steel"], g, "steel")
    if i in P["servo_points"]:
        add(f"Servo_{i}", to_world(servo(), a), C["servo"], g, 13.4)
        add(f"Horn_{i}", to_world(horn, a), C["white"], g, 0.5)
        add(f"Link_{i}", to_world(link, a), C["steel"], g, 0.2)
        loop = Part.makeTorus(3.2, 0.9, V(0, 0, 20.2), V(0, 1, 0))
        rope = cyl_dir(1.0, 420, (3.2 * math.sin(TH), 0, 20.2 + 3.2 * math.cos(TH)),
                       (math.sin(TH), 0, math.cos(TH)))
        add(f"Cable_{i}_to_drone", to_world(loop.fuse(rope), a), C["cable"], g, 1.0)
    add(f"Anchor_{i}", Part.makeSphere(2.5, V(*polar(P["anchor_r"], a), ZT1 + PIN_DZ)), C["red"], "Frames", 0.0)

# ---------------------------------------------------------------- payload interface (rig side)
LUGS = [45 + 90 * k for k in range(4)]
def receiver():
    s = cyl(95, 0, 5).fuse(cyl(35, 5, 10.5))
    cut = [cyl(15.15, -1, 11)]
    cut += holes_at(5.5, P["lug_r"], LUGS, -1, 6)                                  # lug entry
    cut += holes_at(1.6, 25, [0, 90, 180, 270], -1, 11) + holes_at(3.0, 25, [0, 90, 180, 270], -1, 3.5)
    cut += [cyl(2.1, -1, 4.5, 45, 0)]                                               # index pin
    cut += holes_at(1.6, 90, [P["lock_deg"]], -1, 6)                               # safety pin
    cut += holes_at(3.0, 70, [180], -1, 6)                                          # ball plunger
    cut += [sector(68, 88, a + 25, a + 65, 1.2, 6) for a in (0, 90, 180, 270)]      # lightening pockets
    return s.cut(cut)

def collar_cap():
    s = cyl(42, 10.5, ZB).cut(cyl(15.15, 10, ZB + 1))
    return s.cut(holes_at(1.6, 25, [0, 90, 180, 270], 10, ZB + 1))

def lock_ring():
    L = P["lock_deg"]
    s = cyl(78, 5.2, 9.2).cut(cyl(35.3, 5, 10))
    s = s.fuse([rotz(box(70, 135, -8, 8, 5.2, 9.2), L), cyl(5, 5.2, 15, *polar(128, L))])
    cut = []
    for a in LUGS:
        cut.append(sector(P["lug_r"] - 2.8, P["lug_r"] + 2.8, a - 3, a + L, 5, 10))
        cut.append(cyl(5.5, 5, 10, *polar(P["lug_r"], a + L)))
        cut.append(cyl(2.8, 5, 10, *polar(P["lug_r"], a - 3)))
    cut += holes_at(1.6, 90, [L], 5, 10)
    cut += holes_at(1.5, 70, [180, 180 + L], 5.0, 6.2)                              # detent dimples
    cut += [sector(40, 52, a + 10, a + 80, 4, 10) for a in (0, 90, 180, 270)]
    return s.cut(cut)

add("Receiver", receiver(), C["petg"], "PayloadInterface", "petg")
add("CollarCap", collar_cap(), C["petg"], "PayloadInterface", "petg")
add("LockRing_4lug", lock_ring(), C["red"], "PayloadInterface", "petg")
add("BallPlunger_M6", cyl(3.0, -4, 5.2, *polar(70, 180)), C["steel"], "PayloadInterface", 2.0)
add("SafetyPin", cyl(1.5, -6, 13, *polar(90, P["lock_deg"])).fuse(
    Part.makeTorus(6, 0.8, V(*polar(90, P["lock_deg"]), -7), V(1, 0, 0))), C["steel"], "PayloadInterface", 1.0)
add("ReceiverBolts", Part.makeCompound([cyl(1.5, 0.5, ZB1 + 2, *polar(25, a)).fuse(cyl(2.75, 0.5, 3.5, *polar(25, a)))
                                        for a in (0, 90, 180, 270)]), C["steel"], "PayloadInterface", 2.4)

# ---------------------------------------------------------------- payload adapter (detachable)
def adapter():
    s = cyl(75, -6, 0).fuse([cyl(15, 0, 6), Part.makeCone(15, 13, 2, V(0, 0, 6))])
    s = s.cut(holes_at(2.0, 25 * math.sqrt(2), LUGS, -7, -2) + holes_at(2.0, 50 * math.sqrt(2), LUGS, -7, -2))
    return s.cut([sector(28, 48, a + 15, a + 75, -4.5, 1) for a in LUGS])

add("PayloadAdapter", adapter(), C["petg2"], "PayloadAdapter", "petg")
add("IndexPin", cyl(2.0, -4, 4, 45, 0), C["steel"], "PayloadAdapter", "steel")
add("LugStuds_M5", Part.makeCompound([cyl(2.5, -6, 10.2, *polar(P["lug_r"], a)).fuse(
    cyl(4.75, 10.2, 12.95, *polar(P["lug_r"], a))) for a in LUGS]), C["steel"], "PayloadAdapter", 12.0)
add("ExamplePayload_400g", box(-80, 80, -80, 80, -86, -6), C["payload"], "Payload", 400.0)

# ---------------------------------------------------------------- avionics (top plate)
Z0 = ZT1
pi_holes = [(x, y) for x in (-39, 19) for y in (37.5, 86.5)]
add("Pi4_standoffs", Part.makeCompound([cyl(2.5, Z0, Z0 + 8, x, y) for x, y in pi_holes]), C["al"], "Avionics", 3.0)
add("Pi4_PCB", box(-42.5, 42.5, 34, 90, Z0 + 8, Z0 + 9.4), C["pcb"], "Avionics", 36.0)
add("Pi4_ports", Part.makeCompound([box(21, 44.5, 36, 52, Z0 + 9.4, Z0 + 22.9), box(27, 44.5, 55, 68, Z0 + 9.4, Z0 + 25.4),
                                    box(27, 44.5, 73, 86, Z0 + 9.4, Z0 + 25.4)]), C["al"], "Avionics", 10.0)
add("Pi4_heatsink", box(-15, 0, 55, 70, Z0 + 9.4, Z0 + 19), C["black"], "Avionics", 10.0)
add("Pi4_GPIO", box(-32, 19, 84, 89, Z0 + 9.4, Z0 + 18), C["black"], "Avionics", 0.0)
add("WiFi_USB_adapter", box(44.5, 92, 75, 85, Z0 + 12, Z0 + 20), C["black"], "Avionics", 20.0)
add("Battery_2S_1500mAh", box(-43, 43, -68, -34, Z0, Z0 + 17), C["batt"], "Avionics", 90.0)
add("Battery_straps", Part.makeCompound([box(xa, xb, -70, -32, Z0 + 17, Z0 + 18.2) for xa, xb in ((-35, -15), (15, 35))]),
    C["black"], "Avionics", 4.0)
add("PCA9685_standoffs", Part.makeCompound([cyl(2.5, Z0, Z0 + 6, x, y) for x in (-89.5, -70.5) for y in (-28, 28)]),
    C["al"], "Avionics", 2.0)
add("PCA9685", box(-92.7, -67.3, -31.25, 31.25, Z0 + 6, Z0 + 7.6), C["blue"], "Avionics", 9.0)
add("PCA9685_headers", box(-92, -86, -26, 26, Z0 + 7.6, Z0 + 16), C["black"], "Avionics", 0.0)
add("UBEC_5V", box(70, 92, -32, -12, Z0, Z0 + 9), C["black"], "Avionics", 15.0)
add("PowerSwitch", box(95, 107, 20, 32, Z0, Z0 + 10), C["red"], "Avionics", 5.0)
add("IMU", box(-12.5, 12.5, -10, 10, Z0 + 5, Z0 + 6.6).fuse(box(-3, 3, -3, 3, Z0 + 6.6, Z0 + 7.6)), C["purple"], "Avionics", 3.0)
add("Wiring_allowance", Part.Shape(), C["black"], "Avionics", 30.0)

# frame tripod at the payload interface (the pose the system places)
L_AX = 70
add("PayloadFrame_X", cyl_dir(1.5, L_AX, (0, 0, -1), (1, 0, 0)), (1.0, 0.0, 0.0), "Frames", 0.0)
add("PayloadFrame_Y", cyl_dir(1.5, L_AX, (0, 0, -1), (0, 1, 0)), (0.0, 0.8, 0.0), "Frames", 0.0)
add("PayloadFrame_Z", cyl_dir(1.5, L_AX, (0, 0, -1), (0, 0, -1)), (0.0, 0.0, 1.0), "Frames", 0.0)

# ---------------------------------------------------------------- mass report
DENS = dict(ply=0.45e-3, petg=1.27e-3 * 0.6, cf=1.55e-3, al=2.7e-3, steel=7.85e-3)   # g/mm^3; PETG at ~60 % fill
def mass_cg(shape, mat):
    if isinstance(mat, str):
        if shape.isNull() or shape.Volume <= 0: return 0.0, V(0, 0, 0)
        return shape.Volume * DENS[mat], shape.CenterOfMass if hasattr(shape, "CenterOfMass") else shape.BoundBox.Center
    if shape.isNull(): return float(mat), V(0, 0, ZT1 + 5)
    return float(mat), shape.BoundBox.Center

rows, groups = [], {}
for name, shape, col, grp, mat in PARTS:
    m, cg = mass_cg(shape, mat)
    rows.append((name, grp, m, cg))
    groups[grp] = groups.get(grp, 0) + m

def total(exclude=()):
    M = sum(m for n, g, m, c in rows if g not in exclude)
    cg = sum((c * m for n, g, m, c in rows if g not in exclude), V(0, 0, 0)) * (1.0 / M)
    return M, cg

lines = ["CASTOR payload rig v0.1 - CAD mass estimate (densities: poplar ply 0.45, PETG 1.27 x 0.6 fill, CF 1.55, "
         "Al 2.7, steel 7.85 g/cm3; COTS from typical datasheets)", ""]
for g in sorted(groups): lines.append(f"  {g:28s} {groups[g]:7.1f} g")
z_anchor = ZT1 + PIN_DZ
for label, ex in (("rig only (no adapter, no payload)", ("Payload", "PayloadAdapter")),
                  ("rig + adapter", ("Payload",)), ("rig + adapter + 400 g payload", ())):
    M, cg = total(ex)
    lines.append(f"  {label:36s} {M:7.1f} g   CG z = {cg.z:6.1f} mm ({cg.z - z_anchor:+6.1f} vs anchor plane), "
                 f"xy = ({cg.x:5.1f}, {cg.y:5.1f})")
lines.append(f"  anchor plane z = {z_anchor:.1f} mm above the payload interface; anchor radius {P['anchor_r']} mm")
report = "\n".join(lines)
print(report)
os.makedirs(OUT, exist_ok=True)
open(os.path.join(OUT, "mass_report.txt"), "w").write(report + "\n")

# ---------------------------------------------------------------- document
doc = App.newDocument("CASTOR_payload_rig")
grp_objs = {}
root = doc.addObject("App::DocumentObjectGroup", "PayloadRig")
for name, shape, col, grp, mat in PARTS:
    if shape.isNull(): continue
    if grp not in grp_objs:
        grp_objs[grp] = doc.addObject("App::DocumentObjectGroup", grp); root.addObject(grp_objs[grp])
    o = doc.addObject("Part::Feature", name); o.Shape = shape; grp_objs[grp].addObject(o)
    if App.GuiUp:
        o.ViewObject.ShapeColor = col
        if grp == "Payload": o.ViewObject.Transparency = 55
doc.recompute()
fc = os.path.join(OUT, "CASTOR_payload_rig.FCStd")
doc.saveAs(fc)
import Import
Import.export([o for o in doc.Objects if o.TypeId == "Part::Feature"], os.path.join(OUT, "CASTOR_payload_rig.step"))
print("saved", fc)

if App.GuiUp:
    import FreeCADGui as Gui
    v = Gui.ActiveDocument.ActiveView
    v.viewIsometric(); Gui.SendMsgToActiveView("ViewFit")
    if os.environ.get("RIG_SHOTS"):
        sd = OUT
        for nm, fn in (("iso", v.viewIsometric), ("front", v.viewFront), ("top", v.viewTop),
                       ("right", v.viewRight), ("bottom", v.viewBottom)):
            fn(); Gui.SendMsgToActiveView("ViewFit")
            v.saveImage(os.path.join(sd, f"payload_rig_{nm}.png"), 2400, 1500, "White")
        v.viewIsometric(); Gui.SendMsgToActiveView("ViewFit")
