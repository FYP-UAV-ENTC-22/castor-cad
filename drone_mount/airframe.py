# The S500 around the cable mount: reference geometry, never made, only something to fit against and clash-check.
#
# Our own solids, drawn from numbers measured in Holybro's published frame CAD (S500-C1_ASM.step, 2025-01-15, measured
# 2026-12-15 in FreeCAD) and in two GrabCAD models of the same frame. No third-party geometry is used or shipped.
#
# Frame of this assembly: x along the battery rails (fore and aft), y across them, z up, and **z = 0 is the rail
# axis**, because every number of the mount is a depth below the rails. The drone body frame that `s500.yaml`, Pegasus
# and RAPTOR use has its origin at the middle of the arm plane, 24.1 mm above the rail axis (BODY_Z). Units mm.
import Part
from FreeCAD import Vector as V

from lib.shapes import box

BODY_Z = 24.07          # the drone body origin (middle of the arm plane) above the rail axis

AF = dict(
    # ---- bottom plate and the arms above it
    plate_x=196.0, plate_y=118.0, plate_t=2.0,
    plate_z=13.0,                 # underside of the bottom plate, above the rail axis
    arm_h=17.9,                   # between the plates
    top_plate=120.5, top_plate_t=1.6,
    # ---- the two battery rails
    rail_d=10.0, rail_bore=8.0,   # 10 outside, 8 inside (from the tube's volume: 7012 mm3 over 248)
    rail_cl=59.0,                 # centre to centre. MEASURE: Holybro's CAD says 59.0, a GrabCAD model says 60.0
    rail_len=248.0,
    # ---- the stock battery mount, which hangs off those rails and slides along them.
    # Kiran keeps it near the centre for the centre of gravity, so it is drawn centred.
    hanger_t=9.5, hanger_cl=70.0, hanger_w=69.4, hanger_top=7.3, hanger_bottom=31.5,
    tray_x=100.0, tray_y=40.3, tray_t=2.0, tray_top=31.5,
    strap_x=91.5, strap_y=24.0, strap_t=2.0,
    holder_x=0.0,                 # where the holder sits along the rails
    # ---- battery, as s500.yaml budgets it (4S); it rests on the tray
    batt=(135.0, 43.0, 35.0),
    # ---- landing gear: one 16 mm tube per side, down and outward to a 10 mm skid in foam
    pole_d=16.0, pole_top_cl=87.0, pole_x=1.5, pole_top=11.0,
    skid_cl=186.9, skid_z=147.0, skid_d=10.0, foam_d=19.7, skid_len=248.0, foam_len=93.0,
)
GROUND = AF["skid_z"] + AF["foam_d"] / 2          # 156.9 below the rail axis


def rails():
    """The two rails, as tubes."""
    out = []
    for s in (1, -1):
        y = s * AF["rail_cl"] / 2
        t = Part.makeCylinder(AF["rail_d"] / 2, AF["rail_len"], V(-AF["rail_len"] / 2, y, 0), V(1, 0, 0))
        b = Part.makeCylinder(AF["rail_bore"] / 2, AF["rail_len"] + 2, V(-AF["rail_len"] / 2 - 1, y, 0), V(1, 0, 0))
        out.append(t.cut(b))
    return out


def plates():
    """Bottom plate, the arm layer as one block, and the top plate: only to see what is above the mount."""
    z0 = AF["plate_z"]
    bottom = box(-AF["plate_x"] / 2, AF["plate_x"] / 2, -AF["plate_y"] / 2, AF["plate_y"] / 2, z0, z0 + AF["plate_t"])
    a0 = z0 + AF["plate_t"]
    arms = box(-AF["top_plate"] / 2, AF["top_plate"] / 2, -AF["top_plate"] / 2, AF["top_plate"] / 2, a0, a0 + AF["arm_h"])
    top = box(-AF["top_plate"] / 2, AF["top_plate"] / 2, -AF["top_plate"] / 2, AF["top_plate"] / 2,
              a0 + AF["arm_h"], a0 + AF["arm_h"] + AF["top_plate_t"])
    return [bottom, arms, top]


def battery_mount():
    """The stock holder: two hanger plates with a window the battery passes through, the tray under them, and the
    strap plate under that. Remodelled from the measurements, not copied from anyone's file.

    The window is drawn as the battery's cross-section plus clearance, which is an assumption: the hangers are mostly
    air in the model (21 % solid), but their exact opening was not measured. It does not affect the mount, whose only
    constraint from the holder is how far the holder reaches below the rails."""
    done, x0 = [], AF["holder_x"]
    bx, by, bz = AF["batt"]
    for s in (1, -1):
        x = x0 + s * AF["hanger_cl"] / 2
        h = box(x - AF["hanger_t"] / 2, x + AF["hanger_t"] / 2, -AF["hanger_w"] / 2, AF["hanger_w"] / 2,
                -AF["hanger_bottom"], AF["hanger_top"])
        for sy in (1, -1):        # the rails pass through it
            y = sy * AF["rail_cl"] / 2
            h = h.cut(Part.makeCylinder(AF["rail_d"] / 2 + 0.1, AF["hanger_t"] + 2,
                                        V(x - AF["hanger_t"] / 2 - 1, y, 0), V(1, 0, 0)))
        h = h.cut(box(x - AF["hanger_t"] - 1, x + AF["hanger_t"] + 1, -(by + 4) / 2, (by + 4) / 2,
                      -AF["tray_top"], -AF["tray_top"] + bz + 2))                      # the battery passes through
        done.append(h)
    tray = box(x0 - AF["tray_x"] / 2, x0 + AF["tray_x"] / 2, -AF["tray_y"] / 2, AF["tray_y"] / 2,
               -AF["tray_top"] - AF["tray_t"], -AF["tray_top"])
    strap = box(x0 - AF["strap_x"] / 2, x0 + AF["strap_x"] / 2, -AF["strap_y"] / 2, AF["strap_y"] / 2,
                -AF["tray_top"] - AF["tray_t"] - AF["strap_t"], -AF["tray_top"] - AF["tray_t"])
    return done + [tray, strap]


def battery():
    """Where the pack sits: on the tray, through the hangers' window. MEASURE on the real drone: this is the number
    that sets how high the mount's joint can be."""
    bx, by, bz = AF["batt"]
    z0 = -AF["tray_top"]
    return box(AF["holder_x"] - bx / 2, AF["holder_x"] + bx / 2, -by / 2, by / 2, z0, z0 + bz)


def landing_gear():
    """One tube per side from under the plate, angled out and down to a skid tube in two foam sleeves."""
    out = []
    for s in (1, -1):
        y0, y1 = s * AF["pole_top_cl"] / 2, s * AF["skid_cl"] / 2
        a = V(AF["pole_x"], y0, AF["pole_top"])
        b = V(AF["pole_x"], y1, -AF["skid_z"])
        d = b - a
        out.append(Part.makeCylinder(AF["pole_d"] / 2, d.Length, a, d.normalize()))
        out.append(Part.makeCylinder(AF["skid_d"] / 2, AF["skid_len"], V(-AF["skid_len"] / 2, y1, -AF["skid_z"]), V(1, 0, 0)))
        for sx in (1, -1):        # the foam the drone stands on
            x = sx * (AF["skid_len"] / 2 - AF["foam_len"] / 2 - 10.0)
            out.append(Part.makeCylinder(AF["foam_d"] / 2, AF["foam_len"],
                                         V(x - AF["foam_len"] / 2, y1, -AF["skid_z"]), V(1, 0, 0)))
    return out


# name, shape, colour, group: what the pictures and the clash check use
C = dict(carbon=(0.13, 0.14, 0.16), plate=(0.20, 0.22, 0.26), holder=(0.10, 0.10, 0.12),
         batt=(0.35, 0.30, 0.55), foam=(0.55, 0.55, 0.58))


def reference_parts(with_battery=True):
    out = []
    for i, s in enumerate(rails()):
        out.append((f"Rail_{i}", s, C["carbon"], "Airframe"))
    for n, s in zip(("BottomPlate", "Arms", "TopPlate"), plates()):
        out.append((n, s, C["plate"], "Airframe"))
    for i, s in enumerate(battery_mount()):
        out.append((f"StockHolder_{i}", s, C["holder"], "StockHolder"))
    if with_battery:
        out.append(("Battery", battery(), C["batt"], "Battery"))
    names = ("Pole", "Skid", "Foam", "Foam")
    for i, s in enumerate(landing_gear()):
        out.append((f"Gear_{names[i % 4]}_{i}", s, C["foam"] if "Foam" in names[i % 4] else C["carbon"], "LandingGear"))
    return out
