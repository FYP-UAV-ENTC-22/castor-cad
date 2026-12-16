# Checks the latch on the computer: geometry in motion, springs, closing by hand, release with and without load.
#   freecadcmd latch_check.py            (SOL=mini for the small solenoid)
# Prints every number it judges by. Friction values: steel on ABS 0.06-0.12 measured in the literature; 0.3 used as worst case.
import functools, math, os, sys
print = functools.partial(print, flush=True)
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in globals() else os.getcwd()
sys.path[:0] = [HERE, os.path.dirname(HERE)]                       # this folder, then the repository root for lib/
import latch as K
from latch import L, A, B, Q
from lib.shapes import rot
from FreeCAD import Vector as V

SOL = os.environ.get("SOL", "jf0530")
TOL = 0.02                      # mm3 of overlap counted as touching, not colliding
bad = []
def vol(a, b): return a.common(b).Volume if a.BoundBox.intersect(b.BoundBox) else 0.0
def check(name, ok, info=""):
    print(("  ok    " if ok else "  FAIL  ") + name + (" : " + info if info else ""))
    if not ok: bad.append(name)

fork0, brg0, pawl0 = K.fork(), K.bearing(), K.pawl(SOL)
PAD_T = K.pad_t(SOL)
glued = K.pawl(None).fuse(K.pawl_pad(SOL)).removeSplitter() if PAD_T else None   # an older print with the pad glued on
nose0 = fork0.fuse(brg0)
hw = K.hardware(SOL)
body, lid = K.body(SOL), K.lid(SOL)
fixed = body.fuse([lid, hw["Solenoid"][0], hw["Spacers"][0], hw["Washers"][0]])
f = K.SPRINGS["fork"]
print(f"latch {SOL}: fork pivot (0,0), bar ({A},0), bearing ({-B},0), pawl pivot ({Q[0]:.2f},{Q[1]:.2f}); "
      f"cavity {L['cavity']:.1f}, fork {L['fork_t']:.1f} thick, cheeks {L['cheek']}, pins {K.PIVOT_LEN} / {K.BEARING_PIN_LEN} mm")

print("1 latched: every pair of parts")
m = K.moving(0, 0, SOL)
parts = dict(m); parts.update(body=body, lid=lid, solenoid=hw["Solenoid"][0], spacers=hw["Spacers"][0], washers=hw["Washers"][0])
touch = {("fork", "bearing"), ("bearing", "pawl"), ("fork", "fork_plunger"), ("pawl", "pawl_pin"), ("bearing", "bearing_pin"),
         ("pawl", "pawl_spring"), ("pawl", "body"),
         ("pawl_spring", "spacers")}                          # the torsion spring's legs must not go into the body at all
press = {("fork", "bearing_pin")}                        # pressed in on purpose
names = list(parts); worst = []
for i in range(len(names)):
    for j in range(i + 1, len(names)):
        a, b = names[i], names[j]
        if (a, b) in press or (b, a) in press: continue
        v = vol(parts[a], parts[b])
        if v > (0.3 if (a, b) in touch or (b, a) in touch else TOL): worst.append((a, b, round(v, 2)))
check("no part overlaps another", not worst, str(worst) if worst else "")
check("bearing ring clear of the fork's pocket walls (only the raised rings touch it)",
      vol(brg0, fork0) < TOL, f"{vol(brg0, fork0):.3f} mm3")
d = brg0.distToShape(fork0.cut(K.cyl(L['boss_d'] / 2 + 0.01, 0, 30, -B, 0)))[0]
check("bearing's outer ring has clearance to the cheeks", d > 0.05, f"{d:.2f} mm")

print("2 motion")
angles = [-4, -2, -1, 0, 1, 2, 4, 6, 8, 10, 13, 16, 20, 25, 30, 35, 40, 45, 50, 55, L["theta_open"]]
need = {}
for th in angles:
    fk = rot(nose0, th)
    h = vol(fk, fixed)
    if h > TOL: bad.append(f"fork {th}"); print(f"  FAIL  fork at {th} deg hits the housing by {h:.2f} mm3")
    pl = K.plungers(th, 0)
    for k in ("fork_plunger", "fork_spring"):
        h = vol(pl[k], fixed)
        if h > TOL: bad.append(f"{k} {th}"); print(f"  FAIL  {k} at {th} deg hits {h:.2f}")
    hs = vol(pl["fork_spring"], pl["fork_plunger"])
    if hs > TOL: bad.append(f"spring in plunger {th}"); print(f"  FAIL  fork spring goes into the plunger at {th} deg: {hs:.2f}")
    hp = vol(pl["fork_plunger"], rot(fork0, th))
    if hp > 0.3: bad.append(f"fork pin {th}"); print(f"  FAIL  fork plunger digs into the fork at {th} deg: {hp:.2f}")
    phi = None
    for k in range(0, 81):
        if vol(fk, rot(pawl0, 0.5 * k, Q)) < TOL: phi = 0.5 * k; break
    need[th] = phi
print("  pawl angle needed to let the fork pass: " + "  ".join(f"{t}:{v}" for t, v in need.items()))
check("pawl can always get out of the way", all(v is not None for v in need.values()))
pneed = max(v for v in need.values() if v is not None)         # the swing the pawl needs for the fork to pass it
SK = K.SOLENOIDS[SOL]; GAP_TOL = SK["gap_tol"]                # the push tip may sit this much nearer or further than drawn
CLEAR = K.rod_gap(SOL)                                        # tip at rest to the face it pushes on, as drawn
BAND = K.PAD["fit"] if PAD_T else GAP_TOL                     # the pad is cut to the gap measured on the unit in hand
UNFIT = SK["gap"] + GAP_TOL - PAD_T                           # clearance if that is never done and the tip rests furthest out
gaps = [round(CLEAR - BAND, 2), CLEAR, round(CLEAR + BAND, 2)]
phi_full = K.rod_phi(SK["stroke"] - gaps[0], SOL)              # the rod's whole stroke with the tip too near
fixed_pl = fixed.fuse(K.plungers(0, 0)["fork_plunger"])
for ph in sorted({pneed, pneed + 2, round(phi_full + 1, 1)}):
    h = vol(rot(pawl0, ph, Q), fixed_pl)
    check(f"pawl swung to {ph} deg clear of the housing", h < TOL, f"{h:.3f} mm3")
    if glued is not None:
        hg = vol(rot(glued, ph, Q), fixed_pl)
        check(f"pawl with the pad glued on, swung to {ph} deg, clear of the housing", hg < TOL, f"{hg:.3f} mm3")
if glued is not None:
    check("the glued-on pad seats on the tail's flat faces, biting into neither", vol(K.pawl_pad(SOL), K.pawl(None)) < 1e-6)
    check("the glued-on pad is one printable piece", len(K.pawl_pad(SOL).Solids) == 1)
pmax = max(pneed, phi_full)
check("fork plunger keeps touching the fork up to the stop", all(vol(K.plungers(t, 0)["fork_plunger"], rot(fork0, t - 0.3)) > 0 for t in (0, 20, 40, L["theta_open"])))
check("pawl clicks in once the fork is pushed past closed", need[-1] == 0.0 and need[-2] == 0.0)
open_hit = next((t for t in [L["theta_open"] + 0.5 * k for k in range(1, 30)] if vol(rot(nose0, t), fixed) > TOL), None)
check("the open fork lands on its stop", open_hit is not None and open_hit < L["theta_open"] + 3, f"stop at {open_hit} deg")
over = next((-0.5 * k for k in range(8, 41) if vol(rot(nose0, -0.5 * k), fixed) > TOL), -20.0)     # turned hard past closed, the fork hits the body here
g_open, play = K.plunger_guide(open_hit or L["theta_open"]), K.CH - K.PL["w"]
print(f"  fork plunger inside its channel: {K.plunger_guide(0):.1f} mm latched, {g_open:.1f} mm with the fork on its open stop, where it can tip "
      f"{math.degrees(math.atan(play / g_open)):.1f} deg; room behind its tail {K.FP['mouth'] - K.FP['seat'] - K.plunger_guide(over):.1f} mm with the fork turned {-over} deg past closed, where it hits the body")
check("open fork: the plunger is still in its channel by 2 widths or more", g_open > 2 * K.PL["w"], f"{g_open:.1f} mm")
check("the plunger's tail never reaches the channel's end", K.FP["mouth"] - K.FP["seat"] - K.plunger_guide(over) > 0.1)

print("3 springs")
def wahl(c): return (4 * c - 1) / (4 * c - 4) + 0.615 / c
def rate(s): D = s["od"] - s["wire"]; return 79e3 * s["wire"] ** 4 / (8 * D ** 3 * s["coils"])
def solid(s): return (s["coils"] + 2) * s["wire"]
def stress(s, F): D = s["od"] - s["wire"]; return 8 * F * D / (math.pi * s["wire"] ** 3) * wahl(D / s["wire"])
kf = rate(f)
lf = [K.spring_len(t) for t in range(0, int(L["theta_open"]) + 1)]
lo, hi = min(lf), max(lf); Fmax = kf * (f["free"] - lo)
print(f"  fork spring OD {f['od']} wire {f['wire']} free {f['free']}: rate {kf:.3f} N/mm, length {hi:.1f} to {lo:.1f} mm (solid {solid(f):.1f}), "
      f"force {kf * (f['free'] - hi):.2f} to {Fmax:.2f} N, stress {stress(f, Fmax):.0f} MPa")
check("fork spring never solid, always pushing", lo > solid(f) + 0.5 and hi < f["free"] - 0.5)
check("fork spring stress below 900 MPa (35 % of music wire strength)", stress(f, Fmax) < 900)
ts = K.TS; t0, kt = K.torsion_torque(0); t1, _ = K.torsion_torque(pmax)
sig = 32 * t1 / (math.pi * ts["wire"] ** 3) * 1.1
ids = ts["coil_id"] * ts["coils"] / (ts["coils"] + math.radians(K.TS["free_angle"] - (ts["leg_fix"] - ts["leg_move"]) + pmax) / (2 * math.pi))
print(f"  pawl torsion spring wire {ts['wire']}, {ts['coils']} coils, ID {ts['coil_id']}: {kt:.2f} N mm/rad, torque {t0:.2f} at rest to {t1:.2f} at {pmax:.1f} deg, "
      f"stress {sig:.0f} MPa, coil ID shrinks to {ids:.2f} mm")
check("torsion spring stress below 1600 MPa (60 % of music wire strength, bending)", sig < 1600)
check("torsion coil stays loose on the 3 mm pin", ids > 3.05)
def plunger_push(th, mu, mu_wall, closing=False):
    """push of the fork plunger on the fork, normal to the fork's flat, N, and its torque on the fork, N mm. The tilted flat
    pushes the nose sideways; the plunger is held by the channel's mouth on one side and by its own back end on the other,
    so the less of it is in the channel, the harder it presses on the walls. Friction mu on the flat, mu_wall on the walls.
    closing=True: the fork is being pushed shut; None = the plunger jams in its channel."""
    t = math.radians(th); r = K.NOSE_R; s, d = (-1, 1) if closing else (1, -1)
    side = math.sin(t) + s * mu * math.cos(t)                          # per N of push: sideways, and back down the channel
    down = math.cos(t) - s * mu * math.sin(t)
    h = K.fork_plunger_y(th) + r * math.cos(t) - K.FP["mouth"]         # contact point ahead of the channel's mouth
    back = (h * side - r * math.sin(t) * down - r * d * mu_wall * side) / K.plunger_guide(th)
    net = down - d * mu_wall * (abs(side) + 2 * max(back, 0.0))
    if net <= 0: return None
    N = kf * (f["free"] - K.spring_len(th)) / net
    return N, N * (K.fork_lever(th) - s * mu * K.H_FLAT)
def tau_fork(th, mu, mu_wall=None):
    """opening torque from the fork plunger, N mm. The plunger is printed and slides in a printed channel: mu_wall
    defaults to mu + 0.1."""
    return plunger_push(th, mu, mu + 0.1 if mu_wall is None else mu_wall)[1]
def pawl_spring_torque(ph):
    """clockwise (holding) torque of the torsion spring on the pawl, N mm"""
    return K.torsion_torque(ph)[0]
print("  fork opening torque, N mm, friction on the flat 0.12 / 0.30 (channel wall 0.1 more): " + "  ".join(f"{t}:{tau_fork(t, .12):.1f}/{tau_fork(t, .3):.1f}" for t in (0, 20, 40, 60, L["theta_open"])))
check("fork spring opens the fork all the way even at friction 0.3 (wall 0.4)", min(tau_fork(t, .3) for t in range(0, int(L["theta_open"]) + 1)) > 0.3)
shut = {mu: [plunger_push(t, mu, mu, True) for t in range(0, int(L["theta_open"]) + 1)] for mu in (0.12, 0.3, 0.4)}
for mu, v in shut.items():
    print(f"  pushing the fork shut, friction {mu}: " + ("the plunger JAMS" if None in v else f"{max(x[1] for x in v):.1f} N mm at most"))
check("the plunger never jams while the fork is pushed shut, even at friction 0.4", all(None not in v for v in shut.values()))

print("4 the bar")
ys = [-1.6 + 0.1 * i for i in range(197)]
def hits(y, th): return vol(K.bar(y), rot(fork0, th)) > TOL
low = [y for y in ys if y < 5 and not hits(y, 0)]
check("latched: the bar is trapped", bool(low) and max(low) < 1.0, f"bar can sit at y = {min(low):.1f} to {max(low):.1f}")
# pushing the bar in by hand: the fork starts on its open stop and may only be pushed shut by the bar
th, jam, path = L["theta_open"], None, []
for y in reversed(ys):
    if hits(y, th):
        cand = [th - 0.25 * k for k in range(1, 400) if th - 0.25 * k >= -4.5]
        nxt = next((c for c in cand if not hits(y, c)), None)
        if nxt is None or (th - nxt) > 15:
            if not hits(y, min(L["theta_open"], th + 2)): jam = y
            break
        th = nxt
    path.append((round(y, 1), th))
check("pushing the bar in turns the fork shut, nothing jams", jam is None and th <= -0.5, f"fork at {th:.1f} deg with the bar at y = {path[-1][0]}")
y_first = next(y for y, t in path if t < L["theta_open"])
check("open fork: nothing in the mouth above the prong the bar pushes", all(not hits(y, L["theta_open"]) for y in ys if y > y_first + 0.2), f"bar meets the prong at y = {y_first}")
print("  the bar leaves under load along the same path, backwards (the load turns the fork open)")
print("  fork angle while the bar goes in: " + "  ".join(f"y{y}:{t:.0f}" for y, t in path[::12]))
print(f"  hand force at the end: about {(tau_fork(0, .3) + 2) / A:.1f} N on the bar (fork spring plus pawl)")

print("5 release")
ca = math.cos(math.radians(L["alpha"]))
def rod(F, mu):
    N = (F * A / B + tau_fork(0, 0) / B) / ca
    tip = N * (math.sin(math.radians(L["draw"])) + mu * math.cos(math.radians(L["draw"])))
    pivot = N * 0.3 * 1.5
    trip = math.degrees(L["engage"] / L["c"])
    # the pivot friction is counted at the pawl pin
    return N, (tip * L["c"] + pivot + pawl_spring_torque(trip)) / L["d"]
print("   load N   on pawl N   rod N (bearing)   rod N if a plain pin, friction 0.10 / 0.30")
for F in (0, 5, 12, 25, 45):
    print(f"  {F:6d}  {rod(F, 0)[0]:9.1f}   {rod(F, 0.01)[1]:9.2f}          {rod(F, 0.10)[1]:5.2f} / {rod(F, 0.30)[1]:5.2f}")
gst = K.rod_travel(math.degrees(L["engage"] / L["c"]), SOL)       # travel that takes the pawl off the bearing
gclr = K.rod_travel(pneed, SOL)                                   # travel that swings it clear of the fork as well
what = f"the pad on the tail, {PAD_T} mm thick" if PAD_T else "the bare tail"
print(f"  push tip {CLEAR:.1f} mm from {what} at rest, stroke {SK['stroke']}: it meets it with {SK['stroke'] - CLEAR:.1f} mm of stroke "
      f"left, needs {gst:.2f} mm to trip the pawl and {gclr:.2f} mm to swing it the {pneed} deg that lets the fork past")
print(f"  cut to fit within {BAND} mm: clearance {gaps[0]} to {gaps[-1]} mm, so the rod swings the pawl "
      f"{K.rod_phi(SK['stroke'] - gaps[-1], SOL):.1f} to {phi_full:.1f} deg"
      + (f"; with the pad left as drawn and the tip {GAP_TOL} mm further out: clearance {UNFIT:.1f} mm, pawl "
         f"{K.rod_phi(SK['stroke'] - UNFIT, SOL):.1f} deg" if PAD_T else ""))
check(f"solenoid stroke is enough to trip the pawl, even with the tip {GAP_TOL} mm further out than drawn",
      gst + UNFIT + 0.2 < SK["stroke"], f"needs {gst + UNFIT:.2f} mm of {SK['stroke']}")
if PAD_T:
    check(f"the rod swings the pawl the {pneed} deg the fork needs, with the pad cut to fit within {BAND} mm",
          gclr + gaps[-1] + 0.2 < SK["stroke"], f"needs {gclr + gaps[-1]:.2f} mm of {SK['stroke']}")
else:
    print(f"  no pad for this solenoid: the rod only trips the pawl, at most {phi_full:.1f} deg of the {pneed} the fork needs, "
          f"so the fork spring has to push the bearing past it (the no-load rows below)")
check(f"push tip clear of the pawl at rest, even {BAND} mm too near", CLEAR - BAND >= 0.2, f"{CLEAR - BAND:.1f} mm")
t_rod = K.rod_contact(phi_full, SOL)
lo_pad, hi_pad = (L["d"] - 4 + 1.0, L["d"] + 4 - 1.0) if PAD_T else (0.0, L["d"] + 4 - 1.0)
check(f"at the full stroke the push tip still lands on {'the pad' if PAD_T else 'the tail'}, a millimetre inside its ends",
      lo_pad < t_rod < hi_pad, f"{t_rod:.1f} mm down the tail, {lo_pad:.0f} to {hi_pad:.0f} allowed, pawl at {phi_full:.1f} deg")
# no load (slack cable): while the bearing rolls past the pawl, the pawl plunger pushes back; the fork plunger must win
def no_load(phi_rod):
    worst = 99.0; rows = []
    for th in [0.5, 1, 2, 3, 4, 6, 8, 10, 13, 16, 20, 25, 30]:
        fk = rot(brg0, th)
        lo_, hi_ = 0.0, 40.0
        if vol(fk, pawl0) < TOL: continue
        for _ in range(18):
            mid = (lo_ + hi_) / 2
            if vol(fk, rot(pawl0, mid, Q)) < 0.0005: hi_ = mid
            else: lo_ = mid
        ph = hi_
        if ph <= phi_rod: rows.append(f"{th}:rod"); continue                 # the pulse still holds the pawl clear
        pw = rot(pawl0, ph + 0.02, Q)
        dist, pts, _ = fk.distToShape(pw)
        pb, pp = pts[0]
        c = V(-B * math.cos(math.radians(th)), -B * math.sin(math.radians(th)), pb.z)
        n = c - pp; n.normalize()                                          # pawl pushes the bearing along n, through its centre
        arm_q = (pp.x - Q[0]) * n.y - (pp.y - Q[1]) * n.x                  # moment of a unit push about the pawl pivot
        tsp = pawl_spring_torque(ph)
        fmag = -tsp / arm_q if abs(arm_q) > 1e-6 else 1e9                  # push the pawl spring can produce (pawl in balance)
        if fmag < 0: fmag = 0.0                                            # spring pulls the pawl away: no push
        mo = c.x * (fmag * n.y) - c.y * (fmag * n.x)                       # moment of the push about the fork pivot
        net = tau_fork(th, 0.3) + mo
        worst = min(worst, net); rows.append(f"{th}:{net:.1f}")
    return worst, rows
worst_all = 99.0
for gp in sorted(set(gaps + [round(UNFIT, 2)])):
    phi_rod = K.rod_phi(SK["stroke"] - gp, SOL)
    worst, rows = no_load(phi_rod)
    worst_all = min(worst_all, worst)
    print(f"  no-load release, clearance {gp} mm: the rod holds the pawl at {phi_rod:.1f} deg during the pulse; fork torque left, N mm:")
    print("    " + "  ".join(rows))
check("no-load release: the fork always keeps opening", worst_all > 1.0,
      "the rod holds the pawl clear the whole way, the fork spring never has to shove the bearing past it"
      if worst_all > 98 else f"smallest margin {worst_all:.1f} N mm")
print("RESULT: " + ("all checks pass" if not bad else "FAILED: " + ", ".join(bad)))
